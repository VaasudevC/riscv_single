int fib(int n) {
    int a = 0, b = 1, c, i = 2;
    if (n == 0) return 0;
    while (i != n + 1) { c = a + b; a = b; b = c; i = i + 1; }
    return b;
}
int main(void) { return fib(11); }
