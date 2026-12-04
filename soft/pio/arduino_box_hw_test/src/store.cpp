/* Shared record buffer for the bench's flash-backed state: the validation
 * campaign keeps its record in sector 7 and the tune in progress keeps its
 * own in sector 6. The two records are encoded the same way and both use the
 * raw flash backend here, so one erase can never touch the other record */
#include "hwtest.h"

#include <stm32f4xx_hal.h>
#include <string.h>

static uint8_t store_buffer[STORE_BUFFER_SIZE] __attribute__((aligned(4)));

void store_reset()
{
    memset(store_buffer, 0xFF, sizeof(store_buffer));
}

uint8_t store_get_u8(uint16_t position)
{
    return store_buffer[position];
}

uint16_t store_get_u16(uint16_t position)
{
    return static_cast<uint16_t>(
        store_get_u8(position) |
        (static_cast<uint16_t>(store_get_u8(static_cast<uint16_t>(position + 1))) << 8));
}

void store_put_u8(uint16_t position, uint8_t value)
{
    store_buffer[position] = value;
}

void store_put_u16(uint16_t position, uint16_t value)
{
    store_put_u8(position, static_cast<uint8_t>(value & 0xFFU));
    store_put_u8(static_cast<uint16_t>(position + 1), static_cast<uint8_t>(value >> 8));
}

/* Sum of every byte before the checksum: a torn write leaves a record with
 * the right magic, and the sum is what rejects it */
uint16_t store_checksum(uint16_t end)
{
    uint16_t sum = 0;
    for (uint16_t position = 0; position < end; ++position)
    {
        sum = static_cast<uint16_t>(sum + store_buffer[position]);
    }
    return sum;
}

void store_flash_load(uint32_t address, uint16_t size)
{
    memcpy(store_buffer, reinterpret_cast<const void *>(address), size);
}

static bool store_flash_erase_sector(uint32_t sector)
{
    FLASH_EraseInitTypeDef erase = {};
    erase.TypeErase              = FLASH_TYPEERASE_SECTORS;
    erase.Banks                  = FLASH_BANK_1;
    erase.Sector                 = sector;
    erase.NbSectors              = 1;
    erase.VoltageRange           = FLASH_VOLTAGE_RANGE_3;

    uint32_t sectorError = 0;
    return HAL_FLASHEx_Erase(&erase, &sectorError) == HAL_OK;
}

bool store_flash_save(uint32_t address, uint32_t sector, uint16_t size)
{
    HAL_FLASH_Unlock();
    bool ok = store_flash_erase_sector(sector);

    const uint16_t words = static_cast<uint16_t>((size + 3U) / 4U);
    for (uint16_t word = 0; ok && (word < words); ++word)
    {
        uint32_t value = 0;
        memcpy(&value, &store_buffer[word * 4], sizeof(value));
        ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, address + static_cast<uint32_t>(word) * 4UL,
                               value) == HAL_OK;
    }
    HAL_FLASH_Lock();
    return ok;
}

bool store_flash_erase(uint32_t sector)
{
    HAL_FLASH_Unlock();
    const bool ok = store_flash_erase_sector(sector);
    HAL_FLASH_Lock();
    return ok;
}
