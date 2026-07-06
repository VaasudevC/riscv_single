int double_it(int x) { return x + x; }
int add(int a, int b) { return a + b; }
int main(void) { return add(double_it(40), 19); }
