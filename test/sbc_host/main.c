/* SPDX-License-Identifier: MIT */
#include <stdbool.h>
#include <stdio.h>
bool s3bt_sbc_filter_test(void);
int main(void) {
    bool ok = s3bt_sbc_filter_test();
    puts(ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
