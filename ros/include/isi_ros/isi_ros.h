// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2015-2024 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2015-05-23

#ifndef _isi_ros_h
#define _isi_ros_h

#include <cisst_ros_crtk/mts_ros_crtk_bridge_provided.h>

class isi_ros: public mts_ros_crtk_bridge_provided
{
public:
    isi_ros(const std::string & _da_vinci_component_name,
            cisst_ral::node_ptr_t _node_handle,
            const double _publish_period_in_seconds = 20.0 * cmn_ms,
            const double _tf_period_in_seconds = 20.0 * cmn_ms);

protected:
    std::string m_da_vinci_component_name;
    double m_publish_period_in_seconds;
    double m_tf_period_in_seconds;
};

#endif // _isi_ros_h
