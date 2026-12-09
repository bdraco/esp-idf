/*
 * SPDX-FileCopyrightText: 2019-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <memory>
#include <list>
#include "nvs_types.hpp"
#include "nvs_page.hpp"
#include "partition.hpp"
#include "intrusive_list.h"

namespace nvs
{
class PageManager
{
    using TPageList = intrusive_list<Page>;
    using TPageListIterator = TPageList::iterator;
public:

    PageManager() {}

    ~PageManager();

    esp_err_t load(Partition *partition, uint32_t baseSector, uint32_t sectorCount);

    TPageListIterator begin()
    {
        return mPageList.begin();
    }

    TPageListIterator end()
    {
        return mPageList.end();
    }

    Page& back()
    {
        return mPageList.back();
    }

    uint32_t getPageCount() {
        return mPageCount;
    }

    esp_err_t requestNewPage();

    esp_err_t fillStats(nvs_stats_t& nvsStats);

    esp_err_t eraseFreeSectors(bool all, uint32_t first);

    uint32_t getBaseSector()
    {
        return mBaseSector;
    }

protected:
    friend class Iterator;

    esp_err_t activatePage();

    Page* takePage();

    bool reserveSparePage();

    void releasePage(Page* page, bool needsErase);

    void recyclePage(Page* page);

    void releaseErasedPages();

    static bool isErasedFullPage(const Page* page);

    uint32_t freeRingIndex(uint32_t position) const;

    uint32_t freeSectorNumber(uint32_t ringIndex) const;

    esp_err_t eraseFreeSector(uint32_t ringIndex);

    void setFreeSector(uint32_t ringIndex, uint32_t sectorNumber, bool needsErase);

    void pushFreeSector(uint32_t sectorNumber, bool needsErase);

    // A free sector keeps no Page object, only its offset from mBaseSector in a ring, oldest first.
    // FREE_SECTOR_NEEDS_ERASE marks one that is not blank: corrupt at load, or released with its items erased.
    struct FreeSector : public ExceptionlessAllocatable {
        uint16_t mValue;
    };
    static const uint16_t FREE_SECTOR_NEEDS_ERASE = 0x8000;
    struct SeqNumber : public ExceptionlessAllocatable {
        uint32_t mValue;
    };

    TPageList mPageList;
    std::unique_ptr<FreeSector[]> mFreeSectors;
    // Kept after a page is released so that activating the next one does not allocate
    std::unique_ptr<Page> mSparePage;
    Partition *mPartition = nullptr;
    uint16_t mFreeHead = 0;
    uint16_t mFreeCount = 0;
    uint32_t mBaseSector;
    uint32_t mPageCount;
    uint32_t mSeqNumber;
}; // class PageManager

} // namespace nvs
