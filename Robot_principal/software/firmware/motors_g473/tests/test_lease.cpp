#include <gtest/gtest.h>

extern "C" {
#include "core/lease.h"
}

TEST(Lease, InactiveByDefault)
{
    lease_t l;
    lease_init(&l);
    EXPECT_FALSE(lease_check(&l, 0));
    EXPECT_EQ(l.expirations, 0u);
}

TEST(Lease, ExpiresExactlyAtDeadlineOnce)
{
    lease_t l;
    lease_init(&l);
    lease_grant(&l, 1000, 200);
    EXPECT_TRUE(lease_check(&l, 1199));
    EXPECT_FALSE(lease_check(&l, 1200));
    EXPECT_FALSE(lease_check(&l, 1201));
    EXPECT_EQ(l.expirations, 1u);
}

TEST(Lease, RenewalExtends)
{
    lease_t l;
    lease_init(&l);
    lease_grant(&l, 0, 100);
    lease_grant(&l, 90, 100);
    EXPECT_TRUE(lease_check(&l, 150));
    EXPECT_EQ(l.grants, 2u);
}

TEST(Lease, SurvivesClockWrap)
{
    lease_t l;
    lease_init(&l);
    lease_grant(&l, 0xFFFFFF00u, 0x200);
    EXPECT_TRUE(lease_check(&l, 0xFFFFFFFFu));
    EXPECT_TRUE(lease_check(&l, 0x50));
    EXPECT_FALSE(lease_check(&l, 0x100));
}

TEST(Lease, RevokeIsImmediateAndNotAnExpiration)
{
    lease_t l;
    lease_init(&l);
    lease_grant(&l, 0, 1000);
    lease_revoke(&l);
    EXPECT_FALSE(lease_check(&l, 1));
    EXPECT_EQ(l.expirations, 0u);
}

TEST(Lease, DurationIsCapped)
{
    lease_t l;
    lease_init(&l);
    lease_grant(&l, 0, 0xFFFFFFFFu);
    EXPECT_TRUE(lease_check(&l, 3599999u));
    EXPECT_FALSE(lease_check(&l, 3600000u));
}
