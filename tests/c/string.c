// byte-at-a-time loops - these are what make the compiler emit lb/lbu/sb
// sign vs zero extension is exactly where a load bug hides

#include "test.h"

static const char msg[] = "hello, riscv";
static char buf[32];
static short halves[4];

static int __attribute__((noinline)) my_strlen(const char *s)
{
    const char *p = s;
    while (*p)
        p++;
    return p - s;
}

static void __attribute__((noinline)) my_strcpy(char *d, const char *s)
{
    while ((*d++ = *s++))
        ;
}

static int __attribute__((noinline)) my_strcmp(const char *a, const char *b)
{
    while (*a && *a == *b) {
        a++;
        b++;
    }
    return (int)(unsigned char)*a - (int)(unsigned char)*b;
}

static void __attribute__((noinline)) my_memset(void *d, int c, int n)
{
    unsigned char *p = (unsigned char *)d;
    while (n--)
        *p++ = (unsigned char)c;
}

int main(void)
{
    CHECK(1, my_strlen(msg), 12);

    my_strcpy(buf, msg);
    CHECK(2, my_strlen(buf), 12);
    CHECK(3, my_strcmp(buf, msg), 0);

    buf[0] = 'H';
    CHECK(4, my_strcmp(buf, msg) < 0, 1);

    my_memset(buf, 0xaa, 8);
    CHECK(5, (int)(unsigned char)buf[0], 0xaa);
    CHECK(6, (int)(unsigned char)buf[7], 0xaa);
    CHECK(7, (int)buf[8], 'i');

    // the same byte read signed and unsigned
    signed char sc = (signed char)buf[0];
    unsigned char uc = (unsigned char)buf[0];
    CHECK(8, (int)sc, -86);
    CHECK(9, (int)uc, 170);

    halves[0] = (short)0x8001;
    halves[1] = (short)0x7fff;
    CHECK(10, (int)halves[0], -32767);
    CHECK(11, (int)halves[1], 32767);
    CHECK(12, (int)(unsigned short)halves[0], 0x8001);

    // a halfword store must leave the neighbouring halfword alone
    halves[2] = (short)-1;
    halves[3] = (short)-1;
    halves[2] = 0;
    CHECK(13, (int)halves[3], -1);

    return 0;
}
