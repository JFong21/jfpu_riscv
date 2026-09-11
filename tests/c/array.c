// arrays, indexed loops, sorting in place
// mostly a workout for the load-use stall - an indexed read feeding the compare on the very
// next instruction is the shape a sort loop makes over and over

#include "test.h"

#define N 16

static int data[N];
static int matrix[4][4];

static void __attribute__((noinline)) fill(int *a, int n)
{
    for (int i = 0; i < n; i++)
        a[i] = (n - i) * 3 - 7;
}

static int __attribute__((noinline)) sum(const int *a, int n)
{
    int s = 0;
    for (int i = 0; i < n; i++)
        s += a[i];
    return s;
}

static void __attribute__((noinline)) bubble(int *a, int n)
{
    for (int i = 0; i < n - 1; i++)
        for (int j = 0; j < n - 1 - i; j++)
            if (a[j] > a[j + 1]) {
                int t = a[j];
                a[j] = a[j + 1];
                a[j + 1] = t;
            }
}

int main(void)
{
    fill(data, N);
    CHECK(1, data[0], 41);
    CHECK(2, data[15], -4);
    CHECK(3, sum(data, N), 296);

    bubble(data, N);
    CHECK(4, data[0], -4);
    CHECK(5, data[15], 41);
    CHECK(6, sum(data, N), 296);

    int ordered = 1;
    for (int i = 1; i < N; i++)
        if (data[i - 1] > data[i])
            ordered = 0;
    CHECK(7, ordered, 1);

    for (int r = 0; r < 4; r++)
        for (int c = 0; c < 4; c++)
            matrix[r][c] = r * 4 + c;
    CHECK(8, matrix[0][0], 0);
    CHECK(9, matrix[3][3], 15);
    CHECK(10, matrix[2][1], 9);

    for (int r = 0; r < 4; r++)
        for (int c = r + 1; c < 4; c++) {
            int t = matrix[r][c];
            matrix[r][c] = matrix[c][r];
            matrix[c][r] = t;
        }
    CHECK(11, matrix[1][2], 9);
    CHECK(12, matrix[2][1], 6);

    int *p = data;
    int *end = data + N;
    int negatives = 0;
    while (p < end) {
        negatives += (*p < 0);
        p++;
    }
    CHECK(13, negatives, 2);

    return 0;
}
