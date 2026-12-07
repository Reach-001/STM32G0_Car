/**
 * @file    bsp_flash_param.c
 * @brief   STM32G071 内部 Flash Page 63 掉电存储实现 (64-bit DoubleWord + CRC32)
 */

#include "bsp_flash_param.h"
#include <string.h>

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t payload_size;
    uint32_t crc32;
} flash_param_header_t;

static uint32_t calc_crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0U; i < len; i++)
    {
        crc ^= (uint32_t)data[i];
        for (uint8_t b = 0U; b < 8U; b++)
        {
            if ((crc & 1UL) != 0UL)
            {
                crc = (crc >> 1U) ^ 0xEDB88320UL;
            }
            else
            {
                crc >>= 1U;
            }
        }
    }
    return ~crc;
}

bool bsp_flash_param_read(void *dst, size_t size)
{
    if (dst == NULL || size == 0U || (sizeof(flash_param_header_t) + size) > FLASH_PAGE_SIZE)
    {
        return false;
    }

    const flash_param_header_t *hdr = (const flash_param_header_t *)FLASH_PARAM_ADDR;
    if (hdr->magic != FLASH_PARAM_MAGIC ||
        hdr->version != FLASH_PARAM_VERSION ||
        hdr->payload_size != (uint32_t)size)
    {
        return false;
    }

    const uint8_t *payload = (const uint8_t *)(FLASH_PARAM_ADDR + sizeof(flash_param_header_t));
    if (calc_crc32(payload, size) != hdr->crc32)
    {
        return false;
    }

    memcpy(dst, payload, size);
    return true;
}

bool bsp_flash_param_write(const void *src, size_t size)
{
    if (src == NULL || size == 0U || (sizeof(flash_param_header_t) + size) > FLASH_PAGE_SIZE)
    {
        return false;
    }

    /* 按 8 字节对齐打包头部 + 载荷（最多支持 256 字节参数表） */
    uint8_t staging[256];
    size_t total = sizeof(flash_param_header_t) + size;
    size_t padded = (total + 7U) & ~((size_t)7U);
    if (padded > sizeof(staging))
    {
        return false;
    }

    memset(staging, 0xFF, padded);

    flash_param_header_t hdr;
    hdr.magic = FLASH_PARAM_MAGIC;
    hdr.version = FLASH_PARAM_VERSION;
    hdr.payload_size = (uint32_t)size;
    hdr.crc32 = calc_crc32((const uint8_t *)src, size);

    memcpy(staging, &hdr, sizeof(hdr));
    memcpy(staging + sizeof(hdr), src, size);

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP);
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_OPERR);
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_PROGERR);
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_WRPERR);
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_PGAERR);
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_SIZERR);
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_PGSERR);
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_MISERR);
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_FASTERR);
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_OPTVERR);

    FLASH_EraseInitTypeDef erase = {0};
    uint32_t page_error = 0U;
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = FLASH_BANK_1;
    erase.Page = FLASH_PARAM_PAGE;
    erase.NbPages = 1U;

    bool ok = (HAL_FLASHEx_Erase(&erase, &page_error) == HAL_OK);

    for (size_t offset = 0U; ok && (offset < padded); offset += 8U)
    {
        uint64_t dword = 0ULL;
        memcpy(&dword, staging + offset, sizeof(dword));
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                              FLASH_PARAM_ADDR + (uint32_t)offset,
                              dword) != HAL_OK)
        {
            ok = false;
        }
    }

    HAL_FLASH_Lock();

    if (!ok)
    {
        return false;
    }

    /* 写后回读校验 */
    const flash_param_header_t *written_hdr = (const flash_param_header_t *)FLASH_PARAM_ADDR;
    const uint8_t *written_payload = (const uint8_t *)(FLASH_PARAM_ADDR + sizeof(flash_param_header_t));
    return (written_hdr->magic == FLASH_PARAM_MAGIC) &&
           (written_hdr->crc32 == hdr.crc32) &&
           (memcmp(written_payload, src, size) == 0);
}
