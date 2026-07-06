#define UART_TX_DATA (*((volatile unsigned int *)0x10000000))
#define UART_STATUS  (*((volatile unsigned int *)0x10000008))

void print_char(char c) {
    // Wait until tx_busy (bit 3) is 0
    while (UART_STATUS & 0x08); 
    UART_TX_DATA = c;
}

void print_string(const char *str) {
    while (*str) {
        print_char(*str++);
    }
}

int main() {
    print_string("Hello AXI SoC!\n");
    while(1); // Spin forever
    return 0;
}