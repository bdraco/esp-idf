/*
 * SPDX-FileCopyrightText: 2015-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "nvs_pagemanager.hpp"

using namespace std;

namespace nvs
{
PageManager::~PageManager()
{
    mPageList.clearAndFreeNodes();
}

Page* PageManager::takePage()
{
    if (mSparePage) {
        return mSparePage.release();
    }
    return new (nothrow) Page();
}

void PageManager::pushFreeSector(uint32_t sectorNumber, bool needsErase)
{
    uint32_t tail = mFreeHead + mFreeCount;
    if (tail >= mPageCount) {
        tail -= mPageCount;
    }
    mFreeSectors[tail].mValue = static_cast<uint16_t>(sectorNumber - mBaseSector) | (needsErase ? FREE_SECTOR_NEEDS_ERASE : 0);
    ++mFreeCount;
}

// Moves a page out of use; its sector goes to the back of the free ring and is erased when it is activated again,
// unless the page has been erased already
void PageManager::releasePage(Page* page, bool needsErase)
{
    mPageList.erase(page);
    pushFreeSector(page->getSectorNumber(), needsErase);
    if (mSparePage) {
        delete page;
    } else {
        mSparePage.reset(page);
    }
}

// A FULL page whose items have all been erased holds no data, so it needs no Page object. Its sector joins the free
// ring without being erased; blank sectors ahead of it are used first, so it is erased when stock NVS would have
// garbage collected it. The newest page stays, so the list is never empty.
void PageManager::releaseErasedPages()
{
    for (auto it = begin(); it != end();) {
        Page* page = it;
        ++it;
        if (it != end() && isErasedFullPage(page)) {
            releasePage(page, true);
        }
    }
}

bool PageManager::isErasedFullPage(const Page* page)
{
    return page->state() == Page::PageState::FULL && page->getUsedEntryCount() == 0;
}

esp_err_t PageManager::eraseFreeSector(uint32_t ringIndex)
{
    uint16_t& entry = mFreeSectors[ringIndex].mValue;
    uint32_t sector = mBaseSector + (entry & ~FREE_SECTOR_NEEDS_ERASE);
    auto err = mPartition->erase_range(sector * Page::SEC_SIZE, Page::SEC_SIZE);
    if (err == ESP_OK) {
        entry &= ~FREE_SECTOR_NEEDS_ERASE;
    }
    return err;
}

// Like stock NVS, keep at least one free sector physically erased: garbage collection can then move items without
// erasing first, and firmware without released pages (after an OTA rollback) still finds a free page
esp_err_t PageManager::keepErasedFreeSector()
{
    if (mFreeCount == 0 || mPartition->get_readonly()) {
        return ESP_OK;
    }
    uint32_t index = mFreeHead;
    for (uint32_t i = 0; i < mFreeCount; ++i) {
        if (!(mFreeSectors[index].mValue & FREE_SECTOR_NEEDS_ERASE)) {
            return ESP_OK;
        }
        if (++index == mPageCount) {
            index = 0;
        }
    }
    return eraseFreeSector(mFreeHead);
}

// Released sectors keep the erased items they held until they are reused; erase them so a purge leaves no old data
esp_err_t PageManager::eraseReleasedSectors()
{
    uint32_t index = mFreeHead;
    for (uint32_t i = 0; i < mFreeCount; ++i) {
        if (mFreeSectors[index].mValue & FREE_SECTOR_NEEDS_ERASE) {
            auto err = eraseFreeSector(index);
            if (err != ESP_OK) {
                return err;
            }
        }
        if (++index == mPageCount) {
            index = 0;
        }
    }
    return ESP_OK;
}

esp_err_t PageManager::load(Partition *partition, uint32_t baseSector, uint32_t sectorCount)
{
    if (partition == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    if (sectorCount == 0 || sectorCount >= FREE_SECTOR_NEEDS_ERASE || baseSector + sectorCount > UINT16_MAX + 1) {
        return ESP_ERR_INVALID_ARG;
    }

    mPartition = partition;
    mBaseSector = baseSector;
    mPageCount = sectorCount;
    mPageList.clearAndFreeNodes();
    mSparePage.reset();
    mFreeHead = 0;
    mFreeCount = 0;
    mFreeSectors.reset(new (nothrow) FreeSector[sectorCount]);

    if (!mFreeSectors) return ESP_ERR_NO_MEM;

    for (uint32_t i = 0; i < sectorCount; ++i) {
        Page* page = takePage();
        if (page == nullptr) {
            return ESP_ERR_NO_MEM;
        }
        auto err = page->load(partition, baseSector + i);
        uint32_t seqNumber;
        if (err != ESP_OK || page->getSeqNumber(seqNumber) != ESP_OK) {
            // Blank or corrupt: keep only the sector, and the object for the next one
            mSparePage.reset(page);
            if (err != ESP_OK) {
                return err;
            }
            pushFreeSector(baseSector + i, page->state() != Page::PageState::UNINITIALIZED);
        } else {
            auto pos = std::find_if(std::begin(mPageList), std::end(mPageList), [=](const Page& page) -> bool {
                uint32_t otherSeqNumber;
                return page.getSeqNumber(otherSeqNumber) == ESP_OK && otherSeqNumber > seqNumber;
            });
            if (pos == mPageList.end()) {
                mPageList.push_back(page);
            } else {
                mPageList.insert(pos, page);
            }
            // Keep at most one FULL page with no items, the newest so far, so a partition full of them does not
            // need a Page object per sector while it loads; the newest stays for the recovery steps below
            if (isErasedFullPage(page) && page != &back()) {
                releasePage(page, true);
            } else if (page == &back() && page != &mPageList.front()) {
                auto prev = TPageListIterator(page);
                --prev;
                if (isErasedFullPage(prev)) {
                    releasePage(prev, true);
                }
            }
        }
    }
    if (!mSparePage) {
        // So that the first new page after boot does not depend on the heap; not fatal if it fails
        mSparePage.reset(new (nothrow) Page());
    }

    if (mPageList.empty()) {
        mSeqNumber = 0;
        return activatePage();
    } else {
        uint32_t lastSeqNo;
        auto err = mPageList.back().getSeqNumber(lastSeqNo);
        if (err != ESP_OK) {
            return err;
        }
        mSeqNumber = lastSeqNo + 1;
    }

    // if power went out after a new item for the given key was written,
    // but before the old one was erased, we end up with a duplicate item
    if (!partition->get_readonly()) {
        Page& lastPage = back();
        size_t lastItemIndex = SIZE_MAX;
        Item item;
        size_t itemIndex = 0;
        while (lastPage.findItem(Page::NS_ANY, ItemType::ANY, nullptr, itemIndex, item) == ESP_OK) {
            itemIndex += item.span;
            lastItemIndex = itemIndex;
        }

        if (lastItemIndex != SIZE_MAX) {
            auto last = PageManager::TPageListIterator(&lastPage);
            TPageListIterator it;

            for (it = begin(); it != last; ++it) {

                if ((it->state() != Page::PageState::FREEING) &&
                        (it->eraseItem(item.nsIndex, item.datatype, item.key, Page::DEFAULT_PURGE_AFTER_ERASE, item.chunkIndex) == ESP_OK)) {
                    break;
                }
            }
            if ((it == last) && (item.datatype == ItemType::BLOB_IDX)) {
                /* Rare case in which the blob was stored using old format, but power went just after writing
                * blob index during modification. Loop again and delete the old version blob*/
                for (it = begin(); it != last; ++it) {

                    if ((it->state() != Page::PageState::FREEING) &&
                            (it->eraseItem(item.nsIndex, ItemType::BLOB, item.key, Page::DEFAULT_PURGE_AFTER_ERASE, item.chunkIndex) == ESP_OK)) {
                        break;
                    }
                }
            }
        }

        // check if power went out while page was being freed
        for (auto it = begin(); it!= end(); ++it) {
            if (it->state() == Page::PageState::FREEING) {
                Page* newPage = &mPageList.back();
                if (newPage->state() == Page::PageState::ACTIVE) {
                    auto err = newPage->erase();
                    if (err != ESP_OK) {
                        return err;
                    }
                    releasePage(newPage, false);
                }
                auto err = activatePage();
                if (err != ESP_OK) {
                    return err;
                }
                newPage = &mPageList.back();

                err = it->copyItems(*newPage);
                if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) {
                    return err;
                }

                err = it->erase();
                if (err != ESP_OK) {
                    return err;
                }

                releasePage(it, false);
                break;
            }
        }

        releaseErasedPages();

        // partition should have at least one free page if it is not read-only
        if (mFreeCount == 0) {
            return ESP_ERR_NVS_NO_FREE_PAGES;
        }
        auto eraseErr = keepErasedFreeSector();
        if (eraseErr != ESP_OK) {
            return eraseErr;
        }
    }

    return ESP_OK;
}

esp_err_t PageManager::requestNewPage()
{
    releaseErasedPages();

    if (mFreeCount == 0) {
        return ESP_ERR_NVS_INVALID_STATE;
    }

    // do we have at least two free pages? in that case no erasing is required
    if (mFreeCount >= 2) {
        auto err = activatePage();
        if (err != ESP_OK) {
            return err;
        }
        return keepErasedFreeSector();
    }

    // find the page with the highest number of erased items
    TPageListIterator maxUnusedItemsPageIt;
    size_t maxUnusedItems = 0;
    for (auto it = begin(); it != end(); ++it) {

        auto unused =  Page::ENTRY_COUNT - it->getUsedEntryCount();
        if (unused > maxUnusedItems) {
            maxUnusedItemsPageIt = it;
            maxUnusedItems = unused;
        }
    }

    if (maxUnusedItems == 0) {
        return ESP_ERR_NVS_NOT_ENOUGH_SPACE;
    }

    Page* erasedPage = maxUnusedItemsPageIt;

    // Hold the object for the new page before marking the old one FREEING, so running out of memory cannot leave
    // a page half garbage collected
    Page* newPageObject = takePage();
    if (newPageObject == nullptr) {
        return ESP_ERR_NO_MEM;
    }
    mSparePage.reset(newPageObject);

#ifndef NDEBUG
    size_t usedEntries = erasedPage->getUsedEntryCount();
#endif
    esp_err_t err = erasedPage->markFreeing();
    if (err != ESP_OK) {
        return err;
    }

    // Activating a new page first when markFreeing is done. The data recovery from power loss will be
    // driven by the existence of the (transitional) FREEING state of a page.
    err = activatePage();
    if (err != ESP_OK) {
        return err;
    }

    Page* newPage = &mPageList.back();

    err = erasedPage->copyItems(*newPage);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) {
        return err;
    }

    err = erasedPage->erase();
    if (err != ESP_OK) {
        return err;
    }

#ifndef NDEBUG
    NVS_ASSERT_OR_RETURN(usedEntries == newPage->getUsedEntryCount(), ESP_FAIL);
#endif

    releasePage(erasedPage, false);

    return ESP_OK;
}

esp_err_t PageManager::activatePage()
{
    if (mFreeCount == 0) {
        return ESP_ERR_NVS_NOT_ENOUGH_SPACE;
    }
    Page* p = takePage();
    if (p == nullptr) {
        return ESP_ERR_NO_MEM;
    }
    uint16_t entry = mFreeSectors[mFreeHead].mValue;
    p->loadErased(mPartition, mBaseSector + (entry & ~FREE_SECTOR_NEEDS_ERASE));
    if (entry & FREE_SECTOR_NEEDS_ERASE) {
        auto err = p->erase();
        if (err != ESP_OK) {
            mSparePage.reset(p);
            return err;
        }
    }
    if (++mFreeHead == mPageCount) {
        mFreeHead = 0;
    }
    --mFreeCount;
    mPageList.push_back(p);
    p->setSeqNumber(mSeqNumber);
    ++mSeqNumber;
    return ESP_OK;
}

esp_err_t PageManager::fillStats(nvs_stats_t& nvsStats)
{
    nvsStats.used_entries      = 0;
    nvsStats.free_entries      = 0;
    nvsStats.available_entries = 0;
    nvsStats.total_entries     = 0;
    esp_err_t err = ESP_OK;

    // list of used pages
    for (auto p = mPageList.begin(); p != mPageList.end(); ++p) {
        err = p->calcEntries(nvsStats);
        if (err != ESP_OK) {
            return err;
        }
    }

    // add free pages
    nvsStats.total_entries += mFreeCount * Page::ENTRY_COUNT;
    nvsStats.free_entries  += mFreeCount * Page::ENTRY_COUNT;

    // calculate available entries from free entries by applying reserved page size
    // avoid overflow of size_t declared available_entries in case of free_entries being too low
    nvsStats.available_entries = (nvsStats.free_entries >= Page::ENTRY_COUNT) ? nvsStats.free_entries - Page::ENTRY_COUNT : 0;

    return err;
}

} // namespace nvs
