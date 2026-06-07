#!/usr/bin/env python3
"""
Convert RISC-V objcopy verilog output (bytes) to $readmemh format (32-bit words).
Reads from stdin, writes to stdout.
"""
import sys
import re

# Read all input
data = sys.stdin.read()

# Remove lines starting with @ (address markers)
lines = data.split('\n')
clean_lines = [line for line in lines if not line.strip().startswith('@')]
clean_data = ' '.join(clean_lines)

# Extract hex bytes
bytes_list = re.findall(r'[0-9a-fA-F]{2}', clean_data)

# Convert bytes to 32-bit words (little-endian: 4 bytes -> 1 word)
words = []
for i in range(0, len(bytes_list), 4):
    if i + 4 <= len(bytes_list):
        # Take 4 bytes in little-endian order: bytes[3:2:1:0] -> word
        byte0 = bytes_list[i]
        byte1 = bytes_list[i+1]
        byte2 = bytes_list[i+2]
        byte3 = bytes_list[i+3]
        # Combine as little-endian: byte3 byte2 byte1 byte0
        word = byte3 + byte2 + byte1 + byte0
        words.append(word.upper())
    elif i < len(bytes_list):
        # Partial word at end - pad with zeros
        word = ""
        for j in range(3, -1, -1):
            if i + j < len(bytes_list):
                word = bytes_list[i+j] + word
            else:
                word = "00" + word
        words.append(word.upper())

# Output 32-bit words
for word in words:
    print(word)
