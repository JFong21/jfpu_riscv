// struct layout, narrow members, pointer arithmetic
// a packed-in char or short makes the compiler reach for sb/sh, and those have to land in
// one lane without disturbing the rest of the word

#include "test.h"

struct point {
    int x;
    int y;
};

struct mixed {
    signed char c;
    short       s;
    int         i;
    signed char tail;
};

static struct point pts[4];
static struct mixed m;

static int __attribute__((noinline)) manhattan(struct point p)
{
    int ax = p.x < 0 ? -p.x : p.x;
    int ay = p.y < 0 ? -p.y : p.y;
    return ax + ay;
}

static void __attribute__((noinline)) setp(struct point *p, int x, int y)
{
    p->x = x;
    p->y = y;
}

int main(void)
{
    setp(&pts[0], opaque(3), opaque(4));
    setp(&pts[3], opaque(-5), opaque(12));
    CHECK(1, pts[0].x, 3);
    CHECK(2, pts[3].y, 12);
    CHECK(3, manhattan(pts[0]), 7);
    CHECK(4, manhattan(pts[3]), 17);

    m.c = (signed char)0x81;
    m.s = (short)0x8002;
    m.i = 0x12345678;
    m.tail = 0x7f;
    CHECK(5, (int)(unsigned char)m.c, 0x81);
    CHECK(6, (int)m.c, -127);
    CHECK(7, (int)m.s, -32766);
    CHECK(8, m.i, 0x12345678);
    CHECK(9, (int)m.tail, 0x7f);

    // narrowing a write must not spill into the neighbouring members
    m.c = 0;
    CHECK(10, (int)m.s, -32766);
    CHECK(11, m.i, 0x12345678);
    m.s = 0;
    CHECK(12, m.i, 0x12345678);
    CHECK(13, (int)m.tail, 0x7f);

    struct point *p = pts;
    CHECK(14, (int)((p + 3) - p), 3);
    CHECK(15, (p + 3)->x, -5);

    return 0;
}
