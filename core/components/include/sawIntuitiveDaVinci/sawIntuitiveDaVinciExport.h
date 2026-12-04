// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2011 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2011-07-13

// check if this module is build as a DLL
#ifdef sawIntuitiveDaVinci_EXPORTS
#define CISST_THIS_LIBRARY_AS_DLL
#endif

// include common defines
#include <cisstCommon/cmnExportMacros.h>

// avoid impact on other modules
#undef CISST_THIS_LIBRARY_AS_DLL
