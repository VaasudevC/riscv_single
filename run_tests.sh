#!/bin/bash
# Run the test suite in order, stopping at first failure.

TESTS=(
    "test1.c:42"
    "test2.c:100"
    "test3.c:7"
    "test4.c:55"
    "test5.c:30"
    "test6.c:99"
    "test7.c:5050"
    "test8.c:55"
    "test9.c:89"
)

pass=0
fail=0
cd "$(dirname "$0")"

for spec in "${TESTS[@]}"; do
    file="${spec%%:*}"
    expected="${spec##*:}"

    printf "%-12s (expected %5s) ... " "$file" "$expected"

    make clean -s 2>/dev/null || true
    sim_out=$(make PROG="$file" 2>&1) || true
    output=$(echo "$sim_out" | grep "^OUTPUT:" | head -1 | awk '{print $2}')

    if [ "${output}" = "${expected}" ]; then
        echo "PASS"
        pass=$((pass + 1))
    else
        echo "FAIL  (got: ${output:-<no output>})"
        fail=$((fail + 1))
        echo ""
        echo "--- make output ---"
        echo "$sim_out" | tail -20
        echo "---"
        echo "Stopped at $file. $pass passed, $fail failed."
        exit 1
    fi
done

echo ""
echo "All tests passed: $pass/9"
