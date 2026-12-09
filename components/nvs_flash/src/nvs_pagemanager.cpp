/*
 * SPDX-FileCopyrightText: 2015-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "nvs_pagemanager.hpp"
#include <cstring>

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

bool PageManager::reserveSparePage()
{
    if (!mSparePage) {
        mSparePage.reset(new (nothrow) Page());
    }
    return mSparePage != nullptr;
}

uint32_t PageManager::freeRingIndex(uint32_t position) const
{
    uint32_t index = mFreeHead + position;
    return index >= mPageCount ? index - mPageCount : index;
}

uint32_t PageManager::freeSectorNumber(uint32_t ringIndex) const
{
    return mBaseSector + (mFreeSectors[ringIndex].mValue & ~FREE_SECTOR_NEEDS_ERASE);
}

void PageManager::setFreeSector(uint32_t ringIndex, uint32_t sectorNumber, bool needsErase)
{
    mFreeSectors[ringIndex].mValue = static_cast<uint16_t>(sectorNumber - mBaseSector) | (needsErase ? FREE_SECTOR_NEEDS_ERASE : 0);
}

void PageManager::pushFreeSector(uint32_t sectorNumber, bool needsErase)
{
    setFreeSector(freeRingIndex(mFreeCount++), sectorNumber, needsErase);
}

// Moves a page out of use; its sector goes to the back of the free ring and is erased when it is activated again,
// unless the page has been erased already
void PageManager::releasePage(Page* page, bool needsErase)
{
    mPageList.erase(page);
    pushFreeSector(page->getSectorNumber(), needsErase);
    recyclePage(page);
}

// Keeps a page object that is no longer in use as the spare, or frees it if a spare is already held
void PageManager::recyclePage(Page* page)
{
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
    auto err = mPartition->erase_range(freeSectorNumber(ringIndex) * Page::SEC_SIZE, Page::SEC_SIZE);
    if (err == ESP_OK) {
        mFreeSectors[ringIndex].mValue &= ~FREE_SECTOR_NEEDS_ERASE;
    }
    return err;
}

// Looks at the free sectors from ring position first. With all, erases every one that is not blank: released sectors
// keep the erased items they held until reuse, so a purge erases them. Otherwise, like stock NVS, keeps at least one
// blank: garbage collection can then move items without erasing first, and firmware without released pages (after an
// OTA rollback) still finds a free page.
esp_err_t PageManager::eraseFreeSectors(bool all, uint32_t first)
{
    if (mFreeCount <= first || mPartition->get_readonly()) {
        return ESP_OK;
    }
    for (uint32_t i = first; i < mFreeCount; ++i) {
        uint32_t index = freeRingIndex(i);
        if (!(mFreeSectors[index].mValue & FREE_SECTOR_NEEDS_ERASE)) {
            if (!all) {
                return ESP_OK;
            }
        } else if (all) {
            auto err = eraseFreeSector(index);
            if (err != ESP_OK) {
                return err;
            }
        }
    }
    return all ? ESP_OK : eraseFreeSector(freeRingIndex(first));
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
    mFreeHead = 0;
    mFreeCount = 0;
    mFreeSectors.reset(new (nothrow) FreeSector[sectorCount]);

    if (!mFreeSectors) return ESP_ERR_NO_MEM;

    // Sectors that must be erased before use are kept from the end of the ring until the scan is done, oldest first
    // (corrupt ones before all), then placed behind the blank ones. As in stock NVS, blank sectors are used first and
    // then the oldest pages, so wear is spread even when the device reboots between page rollovers.
    std::unique_ptr<SeqNumber[]> dirtySeqNumbers(new (nothrow) SeqNumber[sectorCount]);
    if (!dirtySeqNumbers) return ESP_ERR_NO_MEM;
    uint32_t dirtyCount = 0;
    auto queueDirtySector = [&](uint32_t sectorNumber, uint32_t seqNumber) {
        uint32_t index = sectorCount - ++dirtyCount;
        for (; index + 1 < sectorCount && dirtySeqNumbers[index + 1].mValue < seqNumber; ++index) {
            dirtySeqNumbers[index] = dirtySeqNumbers[index + 1];
            mFreeSectors[index] = mFreeSectors[index + 1];
        }
        dirtySeqNumbers[index].mValue = seqNumber;
        setFreeSector(index, sectorNumber, true);
    };

    for (uint32_t i = 0; i < sectorCount; ++i) {
        Page* page = takePage();
        if (page == nullptr) {
            return ESP_ERR_NO_MEM;
        }
        auto err = page->load(partition, baseSector + i);
        if (err != ESP_OK) {
            mSparePage.reset(page);
            return err;
        }
        uint32_t seqNumber;
        if (page->getSeqNumber(seqNumber) != ESP_OK) {
            // Blank or corrupt: keep only the sector, and the object for the next one
            if (page->state() == Page::PageState::UNINITIALIZED) {
                pushFreeSector(baseSector + i, false);
            } else {
                queueDirtySector(baseSector + i, 0);
            }
            mSparePage.reset(page);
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
            Page* released = nullptr;
            if (isErasedFullPage(page) && page != &back()) {
                released = page;
            } else if (page == &back() && page != &mPageList.front()) {
                auto prev = TPageListIterator(page);
                --prev;
                if (isErasedFullPage(prev)) {
                    released = prev;
                }
            }
            if (released != nullptr) {
                uint32_t releasedSeqNumber = 0;
                released->getSeqNumber(releasedSeqNumber);
                mPageList.erase(released);
                queueDirtySector(released->getSectorNumber(), releasedSeqNumber);
                recyclePage(released);
            }
        }
    }
    std::memmove(&mFreeSectors[mFreeCount], &mFreeSectors[sectorCount - dirtyCount], dirtyCount * sizeof(FreeSector));
    mFreeCount += dirtyCount;
    if (!partition->get_readonly()) {
        // So that the first new page after boot does not depend on the heap; not fatal if it fails
        reserveSparePage();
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
        auto eraseErr = eraseFreeSectors(false, 0);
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
        // Make sure a sector stays blank behind the one activated before activating it, so a failed erase leaves
        // nothing activated
        auto err = eraseFreeSectors(false, 1);
        if (err != ESP_OK) {
            return err;
        }
        return activatePage();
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
    if (!reserveSparePage()) {
        return ESP_ERR_NO_MEM;
    }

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
    if (mFreeSectors[mFreeHead].mValue & FREE_SECTOR_NEEDS_ERASE) {
        auto err = eraseFreeSector(mFreeHead);
        if (err != ESP_OK) {
            return err;
        }
    }
    Page* p = takePage();
    if (p == nullptr) {
        return ESP_ERR_NO_MEM;
    }
    p->loadErased(mPartition, freeSectorNumber(mFreeHead));
    mFreeHead = freeRingIndex(1);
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
