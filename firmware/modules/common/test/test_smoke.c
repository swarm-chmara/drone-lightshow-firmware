#include "unity.h"

void setUp(void) {}
void tearDown(void) {}

static void test_tool(void) { TEST_ASSERT_EQUAL_INT(11, 5 + 5); }

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_tool);
    return UNITY_END();
}
