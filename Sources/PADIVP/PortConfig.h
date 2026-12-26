#pragma once
// IVP requires exactly one of DEBUG and NDEBUG, even under SwiftPM debug.
#undef DEBUG
#ifndef NDEBUG
#define NDEBUG 1
#endif
#define IVP_VERSION_SDK 1
#define HAVANA_CONSTRAINTS 1
#define HAVOK_MOPP 1
#define VPHYSICS_EXPORTS 1
#define PLATFORM_64BITS 1
#if defined(_WIN32)
#ifndef WIN32
#define WIN32 1
#endif
#define _CRT_SECURE_NO_WARNINGS 1
#elif defined(__APPLE__)
#define OSX 1
#define _OSX 1
#define POSIX 1
#define PLATFORM_POSIX 1
#else
#define LINUX 1
#define _LINUX 1
#define POSIX 1
#endif
// The upstream units predate C++11. Keep the diagnostic scope local to the
// private includes. World.cpp restores the host's warnings after its includes.
#if defined(__clang__)
#pragma clang diagnostic ignored "-Weverything"
#endif
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
