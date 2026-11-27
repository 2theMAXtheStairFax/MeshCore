#include <Arduino.h>
#include <em_msc.h>
#include "InternalFileSystem.h"

#ifndef LFS_FLASH_TOTAL_SIZE
  #define LFS_FLASH_TOTAL_SIZE (32 * FLASH_PAGE_SIZE)
#endif
#define LFS_IO_SIZE 256

// Sizes the linker script's storage region, which sits just below NVM3.
__attribute__((section(".internal_storage"), used))
static const uint8_t storage_reservation[LFS_FLASH_TOTAL_SIZE] = {0};

extern "C" uint32_t linker_storage_begin;

static uint32_t blockAddress(lfs_block_t block, lfs_off_t off) {
  return (uint32_t)&linker_storage_begin + block * FLASH_PAGE_SIZE + off;
}

static int flashRead(const struct lfs_config*, lfs_block_t block, lfs_off_t off, void* buffer, lfs_size_t size) {
  memcpy(buffer, (const void*)blockAddress(block, off), size);
  return LFS_ERR_OK;
}

static int flashProg(const struct lfs_config*, lfs_block_t block, lfs_off_t off, const void* buffer, lfs_size_t size) {
  MSC_Init();
  MSC_Status_TypeDef rc = MSC_WriteWord((uint32_t*)blockAddress(block, off), buffer, size);
  return rc == mscReturnOk ? LFS_ERR_OK : LFS_ERR_IO;
}

static int flashErase(const struct lfs_config*, lfs_block_t block) {
  MSC_Init();
  MSC_Status_TypeDef rc = MSC_ErasePage((uint32_t*)blockAddress(block, 0));
  return rc == mscReturnOk ? LFS_ERR_OK : LFS_ERR_IO;
}

static int flashSync(const struct lfs_config*) {
  return LFS_ERR_OK;
}

static struct lfs_config fs_config = {
  .context = NULL,
  .read = flashRead,
  .prog = flashProg,
  .erase = flashErase,
  .sync = flashSync,

  .read_size = LFS_IO_SIZE,
  .prog_size = LFS_IO_SIZE,
  .block_size = FLASH_PAGE_SIZE,
  .block_count = LFS_FLASH_TOTAL_SIZE / FLASH_PAGE_SIZE,
  .lookahead = 128,

  .read_buffer = NULL,
  .prog_buffer = NULL,
  .lookahead_buffer = NULL,
  .file_buffer = NULL
};

InternalFileSystem InternalFS;

InternalFileSystem::InternalFileSystem() : Adafruit_LittleFS(&fs_config) { }

bool InternalFileSystem::begin() {
  // never erase if the region isn't page aligned
  if ((uint32_t)&linker_storage_begin % FLASH_PAGE_SIZE != 0) return false;

  if (Adafruit_LittleFS::begin()) return true;

  format();
  return Adafruit_LittleFS::begin();
}
