#ifndef FRICTION_TEST_LOG_H
#define FRICTION_TEST_LOG_H
static inline void FrictionTestLog(const char *f,...) { (void)f; }
#define LOGINFO(...) FrictionTestLog(__VA_ARGS__)
#define LOGERROR(...) FrictionTestLog(__VA_ARGS__)
#define LOGWARNING(...) FrictionTestLog(__VA_ARGS__)
#endif
