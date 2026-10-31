#include <gtest/gtest.h>

#include <string>

extern "C" {
#include "core/selftest.h"
}

TEST(Selftest, MasksAndFirstFailure)
{
    selftest_t st;
    selftest_init(&st);
    EXPECT_EQ(selftest_first_failure(&st), 0u);
    selftest_set(&st, ST_IMU_ID, ST_FAIL, "who=0x%02X", 0x72);
    selftest_set(&st, ST_VBAT, ST_WARN, "low");
    selftest_set(&st, ST_MKS_RIGHT, ST_FAIL, "silent");
    EXPECT_EQ(selftest_fail_mask(&st), (1u << ST_IMU_ID) | (1u << ST_MKS_RIGHT));
    EXPECT_EQ(selftest_warn_mask(&st), 1u << ST_VBAT);
    EXPECT_EQ(selftest_first_failure(&st), static_cast<unsigned>(ST_IMU_ID) + 1);
}

TEST(Selftest, FormatHasOneLinePerItem)
{
    selftest_t st;
    selftest_init(&st);
    selftest_set(&st, ST_IMU_ID, ST_PASS, "who=0x%02X", 0x68);
    char buf[1024];
    const size_t n = selftest_format(&st, buf, sizeof buf);
    const std::string s(buf, n);
    EXPECT_NE(s.find("IMU_ID         PASS  who=0x68"), std::string::npos) << s;
    size_t lines = 0;
    for (char c : s) {
        lines += c == '\n';
    }
    EXPECT_EQ(lines, static_cast<size_t>(ST_COUNT));
}

TEST(Selftest, FormatNeverOverflows)
{
    selftest_t st;
    selftest_init(&st);
    char buf[40];
    const size_t n = selftest_format(&st, buf, sizeof buf);
    EXPECT_LT(n, sizeof buf);
    EXPECT_EQ(buf[n], '\0');
}

TEST(Selftest, DetailIsTruncated)
{
    selftest_t st;
    selftest_init(&st);
    selftest_set(&st, ST_VBAT, ST_PASS, "%s", std::string(200, 'x').c_str());
    EXPECT_EQ(std::string(st.detail[ST_VBAT]).size(), sizeof st.detail[0] - 1);
}

TEST(Selftest, OutOfRangeItemIsIgnored)
{
    selftest_t st;
    selftest_init(&st);
    selftest_set(&st, ST_COUNT, ST_FAIL, "x");
    EXPECT_EQ(selftest_fail_mask(&st), 0u);
    EXPECT_STREQ(selftest_item_name(ST_COUNT), "?");
}
