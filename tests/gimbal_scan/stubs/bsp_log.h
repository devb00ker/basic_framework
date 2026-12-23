#ifndef SCAN_TEST_LOG_H
#define SCAN_TEST_LOG_H
static inline void ScanTestLog(const char *format, ...) { (void)format; }
#define LOGINFO(...) ScanTestLog(__VA_ARGS__)
#define LOGERROR(...) ScanTestLog(__VA_ARGS__)
#endif
