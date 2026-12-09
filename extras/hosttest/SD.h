#pragma once
#include <stdint.h>
#include <stddef.h>
typedef int oflag_t;
#define O_RDONLY 0
#define O_RDWR 2
#define O_CREAT 0x40
#define O_EXCL 0x80
#define BUILTIN_SDCARD 254
const uint8_t FAT_TYPE_EXFAT = 64;
struct SdCard { bool readSector(uint32_t, uint8_t*); bool erase(uint32_t, uint32_t); };
struct FsFile { bool open(const char*, oflag_t); bool openNext(FsFile*, oflag_t); bool isDir() const; size_t getName(char*, size_t);
  void close(); uint64_t fileSize() const; bool contiguousRange(uint32_t*, uint32_t*); bool truncate(uint64_t); bool preAllocate(uint64_t);
  bool remove(); bool isBusy(); uint64_t curPosition() const; explicit operator bool() const; size_t write(const void*, size_t); };
struct SdFs { FsFile open(const char*, oflag_t f = O_RDONLY); SdCard* card(); uint8_t fatType() const; };
struct SDClass { bool begin(uint8_t); SdFs sdfs; }; extern SDClass SD;
