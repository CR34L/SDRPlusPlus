#pragma once

#define VERSION_STR "1.3.2"
// Build label shown in the window title and the credits, by target CPU.
#if defined(__aarch64__) || defined(__arm64__)
#define BUILD_PLATFORM_STR "MacOS Silicon"
#elif defined(__x86_64__)
#define BUILD_PLATFORM_STR "MacOS Intel"
#else
#define BUILD_PLATFORM_STR "MacOS"
#endif

#define BUILD_TITLE_STR "SDR++ v" VERSION_STR " by Alexandre Rouma – CR34L Build for " BUILD_PLATFORM_STR " (Built at " __TIME__ ", " __DATE__ ")"
