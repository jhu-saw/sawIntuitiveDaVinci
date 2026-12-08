// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2013-2019 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2013-08-24

#ifndef _mtsIntuitiveDaVinciArmQtWidget_h
#define _mtsIntuitiveDaVinciArmQtWidget_h

#include <cisstMultiTask/mtsComponent.h>

#include <cisstParameterTypes/prmPositionCartesianGet.h>
#include <cisstParameterTypes/prmPositionCartesianGetQtWidget.h>
#include <cisstMultiTask/mtsSystemQtWidget.h>
#include <cisstParameterTypes/prmStateJointQtWidget.h>

#include <QWidget>

class mtsIntuitiveDaVinciArmQtWidget: public QWidget, public mtsComponent
{
    Q_OBJECT;
    CMN_DECLARE_SERVICES(CMN_DYNAMIC_CREATION_ONEARG, CMN_LOG_ALLOW_DEFAULT);

public:
    mtsIntuitiveDaVinciArmQtWidget(const std::string & componentName, double periodInSeconds = 50.0 * cmn_ms);
    ~mtsIntuitiveDaVinciArmQtWidget() {}

    void Configure(const std::string & filename = "");
    void Startup(void);
    void Cleanup(void);

protected:
    virtual void closeEvent(QCloseEvent * event);

private slots:
    void timerEvent(QTimerEvent * event);

private:
    //! setup GUI
    void setupUi(void);
    int TimerPeriodInMilliseconds;

protected:
    struct ArmStruct {
        mtsFunctionRead measured_cp;
        mtsFunctionRead measured_js;
        mtsFunctionRead configuration_js;
        mtsFunctionRead period_statistics;
    } Arm;

private:
    prmPositionCartesianGet m_measured_cp;
    prmStateJoint m_measured_js;
    prmConfigurationJoint m_configuration_js;

    prmPositionCartesianGetQtWidget * QPCGWidget;
    prmStateJointQtWidget * QSJWidget;

    // Timing & messages
    mtsSystemQtWidget * QSysWidget;
    mtsIntervalStatistics IntervalStatistics;
};

CMN_DECLARE_SERVICES_INSTANTIATION(mtsIntuitiveDaVinciArmQtWidget);

#endif // _mtsIntuitiveDaVinciArmQtWidget_h
