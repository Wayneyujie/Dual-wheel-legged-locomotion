#ifndef _FIFO_H_
#define _FIFO_H_

#include <string.h>

struct __kfifo {
    unsigned int    in;
    unsigned int    out;
    unsigned int    mask;
    unsigned int    esize;
    volatile unsigned char spinlock;
    uint8_t            *data;
};

inline unsigned int kfifo_unused(struct __kfifo *fifo)
{
	return (fifo->mask + 1) - (fifo->in - fifo->out);
}

inline unsigned int rounddown_pow_of_two(unsigned int n)
{
    n |= n >> 1;
    n |= n >> 2;
    n |= n >> 4;
    n |= n >> 8;
    n |= n >> 16;
    return n - (n >> 1);
}

int kfifo_is_empty(struct __kfifo *fifo)
{
    return (fifo->in == fifo->out);
}

int kfifo_init(struct __kfifo *fifo, void *buffer,
        unsigned int size, unsigned int esize)
{
    size /= esize;


    size = rounddown_pow_of_two(size);

    fifo->in = 0;
    fifo->out = 0;
    fifo->esize = esize;
    fifo->data = buffer;
    fifo->spinlock = 0;

    if (size < 2) {
        fifo->mask = 0;
        return -1;
    }
    fifo->mask = size - 1;

    return 0;
}

inline void kfifo_copy_in(struct __kfifo *fifo, const uint8_t *src,
        unsigned int len, unsigned int off)
{
    unsigned int size = fifo->mask + 1;
    unsigned int esize = fifo->esize;
    unsigned int l;

    off &= fifo->mask;
    if (esize != 1) {
        off *= esize;
        size *= esize;
        len *= esize;
    }
    l = (len < size - off) ? len : (size - off);

    memcpy(fifo->data + off, src, l);
    memcpy(fifo->data, src + l, len - l);
}

unsigned int kfifo_in(struct __kfifo *fifo,
        const void *buf, unsigned int len)
{
    unsigned int l;

    while (fifo->spinlock);
    fifo->spinlock = 1;
    l = kfifo_unused(fifo);
    if (len > l)
        len = l;

    kfifo_copy_in(fifo, buf, len, fifo->in);
    fifo->in += len;
    fifo->spinlock = 0;
    return len;
}

inline void kfifo_copy_out(struct __kfifo *fifo, uint8_t *dst,
        unsigned int len, unsigned int off)
{
    unsigned int size = fifo->mask + 1;
    unsigned int esize = fifo->esize;
    unsigned int l;

    off &= fifo->mask;
    if (esize != 1) {
        off *= esize;
        size *= esize;
        len *= esize;
    }
    l = (len <size - off) ? len : (size - off);

    memcpy(dst, fifo->data + off, l);
    memcpy(dst + l, fifo->data, len - l);
}

inline unsigned int __kfifo_out_peek(struct __kfifo *fifo,
		void *buf, unsigned int len)
{
	unsigned int l;

	l = fifo->in - fifo->out;
	if (len > l)
		len = l;

	kfifo_copy_out(fifo, buf, len, fifo->out);
	return len;
}

inline unsigned int kfifo_out(struct __kfifo *fifo,
        void *buf, unsigned int len)
{
    while (fifo->spinlock);
    fifo->spinlock = 1;
    len = __kfifo_out_peek(fifo, buf, len);
    fifo->out += len;
    fifo->spinlock = 0;
    return len;
}

#endif /* _FIFO_H_ */