/**
  * @file    module_ringbuffer.h
  * @brief   通用环形缓冲区（多实例，适合 STM32 的 uint32 版本）
  *          由 RT-Thread rt_ringbuffer 移植并修正，所有 rt_ 前缀改为 module_。
  *          使用 uint32_t 存储索引与镜像，避免位域截断问题。
  *          无文件级全局状态，支持任意多个独立实例。
  */

#ifndef MODULE_RINGBUFFER_H
#define MODULE_RINGBUFFER_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 环形缓冲区状态 */
enum module_ringbuffer_state {
    MODULE_RINGBUFFER_EMPTY = 0,   /*!< 空 */
    MODULE_RINGBUFFER_FULL,        /*!< 满 */
    MODULE_RINGBUFFER_HALFFULL     /*!< 半满 */
};

/* 环形缓冲区对象（多实例） */
struct module_ringbuffer {
    uint8_t  *buffer_ptr;      /*!< 缓冲区内存指针 */
    uint32_t  read_index;      /*!< 读索引 */
    uint32_t  write_index;     /*!< 写索引 */
    uint32_t  read_mirror;     /*!< 读镜像，0 或 1 */
    uint32_t  write_mirror;    /*!< 写镜像，0 或 1 */
    uint32_t  buffer_size;     /*!< 缓冲区总大小（字节） */
};

/* 初始化环形缓冲区 */
void module_ringbuffer_init(struct module_ringbuffer *rb, uint8_t *pool, size_t size);

/* 写入数据（空间不足时丢弃新数据） */
size_t module_ringbuffer_put(struct module_ringbuffer *rb, const uint8_t *ptr, size_t length);

/* 强制写入数据（空间不足时覆盖最旧数据） */
size_t module_ringbuffer_put_force(struct module_ringbuffer *rb, const uint8_t *ptr, size_t length);

/* 读取数据 */
size_t module_ringbuffer_get(struct module_ringbuffer *rb, uint8_t *ptr, size_t length);

/* 获取当前可读数据长度 */
size_t module_ringbuffer_data_len(struct module_ringbuffer *rb);

/* 获取当前空闲空间长度 */
size_t module_ringbuffer_space_len(struct module_ringbuffer *rb);

/* 获取环形缓冲区状态 */
enum module_ringbuffer_state module_ringbuffer_status(struct module_ringbuffer *rb);

#ifdef __cplusplus
}
#endif

#endif /* MODULE_RINGBUFFER_H */