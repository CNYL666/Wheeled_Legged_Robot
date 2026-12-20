/**
  * @file    module_ringbuffer.c
  * @brief   通用环形缓冲区实现（多实例，适合 STM32 的 uint32 版本）
  *          由 RT-Thread rt_ringbuffer 去依赖移植并修正：
  *            - 所有 rt_ 前缀标识符改为 module_；
  *            - 使用 uint32_t 存储索引与镜像，消除位域截断；
  *            - get 可读长度使用 module_ringbuffer_data_len()；
  *            - put 空闲量使用 module_ringbuffer_space_len()，满态正确拒绝；
  *            - put_force 读指针按真实溢出量追赶，正确翻转镜像。
  */

#include <string.h>
#include "module_ringbuffer.h"

/*==================== 生命周期 ====================*/

/**
  * @brief 初始化环形缓冲区
  *
  * @param rb   指向环形缓冲区对象的指针
  * @param pool 指向缓冲区内存的指针
  * @param size 缓冲区大小（字节）
  */
void module_ringbuffer_init(struct module_ringbuffer *rb, uint8_t *pool, size_t size) {
    if (rb == NULL || pool == NULL || size == 0) {
        return;
    }

    rb->read_mirror  = 0;
    rb->read_index   = 0;
    rb->write_mirror = 0;
    rb->write_index  = 0;

    rb->buffer_ptr   = pool;
    rb->buffer_size  = (uint32_t)size;
}

/*==================== 状态查询 ====================*/

/**
  * @brief 获取当前可读数据长度
  *
  * @param rb 指向环形缓冲区对象的指针
  * @return 可读字节数
  */
size_t module_ringbuffer_data_len(struct module_ringbuffer *rb) {
    if (rb == NULL || rb->buffer_size == 0) {
        return 0;
    }

    if (rb->read_index == rb->write_index) {
        /* 读写索引相同：镜像相同为空，不同为满 */
        return (rb->read_mirror == rb->write_mirror) ? 0 : rb->buffer_size;
    }

    if (rb->write_mirror != rb->read_mirror) {
        /* 写指针已回绕，读指针未回绕 */
        return rb->buffer_size - rb->read_index + rb->write_index;
    } else {
        /* 同一镜像内，写指针在读指针之后 */
        return rb->write_index - rb->read_index;
    }
}

/**
  * @brief 获取当前空闲空间长度
  *
  * @param rb 指向环形缓冲区对象的指针
  * @return 空闲字节数
  */
size_t module_ringbuffer_space_len(struct module_ringbuffer *rb) {
    if (rb == NULL || rb->buffer_size == 0) {
        return 0;
    }
    return rb->buffer_size - module_ringbuffer_data_len(rb);
}

/**
  * @brief 获取环形缓冲区状态
  *
  * @param rb 指向环形缓冲区对象的指针
  * @return 状态枚举
  */
enum module_ringbuffer_state module_ringbuffer_status(struct module_ringbuffer *rb) {
    if (rb == NULL) {
        return MODULE_RINGBUFFER_EMPTY;
    }

    if (rb->read_index == rb->write_index) {
        return (rb->read_mirror == rb->write_mirror) ?
               MODULE_RINGBUFFER_EMPTY : MODULE_RINGBUFFER_FULL;
    }
    return MODULE_RINGBUFFER_HALFFULL;
}

/*==================== 数据写入 ====================*/

/**
  * @brief 将数据放入环形缓冲区，如果容量不足，丢弃新数据
  *
  * @param rb     指向环形缓冲区对象的指针
  * @param ptra   指向源数据缓冲区的指针
  * @param length 数据大小（字节）
  *
  * @return 实际写入的数据大小
  */
size_t module_ringbuffer_put(struct module_ringbuffer *rb, const uint8_t *ptra, size_t length) {
    size_t size;

    if (rb == NULL || ptra == NULL || length == 0) {
        return 0;
    }

    size = module_ringbuffer_space_len(rb);
    if (size == 0) {
        return 0;
    }

    if (size < length) {
        length = size;
    }

    if (rb->buffer_size - rb->write_index > length) {
        /* 写指针到缓冲区末尾的空间足够 */
        memcpy(&rb->buffer_ptr[rb->write_index], ptra, length);
        rb->write_index += (uint32_t)length;
        return length;
    }

    /* 需要回绕 */
    memcpy(&rb->buffer_ptr[rb->write_index], ptra, rb->buffer_size - rb->write_index);
    memcpy(&rb->buffer_ptr[0], &ptra[rb->buffer_size - rb->write_index],
           length - (rb->buffer_size - rb->write_index));

    rb->write_mirror ^= 1;
    rb->write_index = (uint32_t)(length - (rb->buffer_size - rb->write_index));

    return length;
}

/**
  * @brief 将数据放入环形缓冲区，如果容量不足，覆盖最旧数据
  *
  * @param rb     指向环形缓冲区对象的指针
  * @param ptra   指向源数据缓冲区的指针
  * @param length 数据大小（字节）
  *
  * @return 实际写入的数据大小
  */
size_t module_ringbuffer_put_force(struct module_ringbuffer *rb, const uint8_t *ptra, size_t length) {
    size_t space_length;
    size_t overflow;

    if (rb == NULL || ptra == NULL || length == 0) {
        return 0;
    }

    space_length = module_ringbuffer_space_len(rb);

    if (length > rb->buffer_size) {
        ptra += length - rb->buffer_size;
        length = rb->buffer_size;
    }

    overflow = (length > space_length) ? (length - space_length) : 0;

    if (rb->buffer_size - rb->write_index > length) {
        memcpy(&rb->buffer_ptr[rb->write_index], ptra, length);
        rb->write_index += (uint32_t)length;
    } else {
        memcpy(&rb->buffer_ptr[rb->write_index], ptra, rb->buffer_size - rb->write_index);
        memcpy(&rb->buffer_ptr[0], &ptra[rb->buffer_size - rb->write_index],
               length - (rb->buffer_size - rb->write_index));

        rb->write_mirror ^= 1;
        rb->write_index = (uint32_t)(length - (rb->buffer_size - rb->write_index));
    }

    /* 发生覆盖时，读指针向前追赶 overflow 字节 */
    if (overflow > 0) {
        if (rb->buffer_size - rb->read_index > overflow) {
            rb->read_index += (uint32_t)overflow;
        } else {
            rb->read_mirror ^= 1;
            rb->read_index = (uint32_t)(overflow - (rb->buffer_size - rb->read_index));
        }
    }

    return length;
}

/*==================== 数据读取 ====================*/

/**
  * @brief 从环形缓冲区中读取数据
  *
  * @param rb     指向环形缓冲区对象的指针
  * @param ptra   指向目标数据缓冲区的指针
  * @param length 想要读取的数据大小
  *
  * @return 实际读取的数据大小
  */
size_t module_ringbuffer_get(struct module_ringbuffer *rb, uint8_t *ptra, size_t length) {
    size_t size;

    if (rb == NULL || ptra == NULL || length == 0) {
        return 0;
    }

    size = module_ringbuffer_data_len(rb);
    if (size == 0) {
        return 0;
    }

    if (size < length) {
        length = size;
    }

    if (rb->buffer_size - rb->read_index > length) {
        memcpy(ptra, &rb->buffer_ptr[rb->read_index], length);
        rb->read_index += (uint32_t)length;
        return length;
    }

    memcpy(ptra, &rb->buffer_ptr[rb->read_index], rb->buffer_size - rb->read_index);
    memcpy(&ptra[rb->buffer_size - rb->read_index], rb->buffer_ptr,
           length - (rb->buffer_size - rb->read_index));

    rb->read_mirror ^= 1;
    rb->read_index = (uint32_t)(length - (rb->buffer_size - rb->read_index));

    return length;
}