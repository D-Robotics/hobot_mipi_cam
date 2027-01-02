// Copyright (c) 2026 Horizon Robotics.
// SPDX-License-Identifier: Apache-2.0

#ifndef HOBOT_MIPI_EXPORT_H_
#define HOBOT_MIPI_EXPORT_H_

// Symbols of the core library are hidden by default (-fvisibility=hidden).
// Every declaration that belongs to its public API carries this macro so that
// it is exported explicitly. Nothing else leaves the library, apart from the
// template instantiations and type information the C++ ABI requires. The
// rule is the one hobot_core set.

#if defined(__GNUC__) || defined(__clang__)
#define HOBOT_MIPI_CAM_CORE_API __attribute__((visibility("default")))
#define HOBOT_MIPI_CAM_CORE_LOCAL __attribute__((visibility("hidden")))
#else
#error "mipi_cam_core supports only GCC and Clang"
#endif

#endif  // HOBOT_MIPI_EXPORT_H_
