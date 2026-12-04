// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2015-2017 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2015-07-13

#ifndef _mtsIntuitiveDaVinciQt_h
#define _mtsIntuitiveDaVinciQt_h

#include <cisstCommon/cmnGenericObject.h>
#include <sawIntuitiveDaVinci/mtsIntuitiveDaVinci.h>
#include <sawIntuitiveDaVinci/mtsIntuitiveDaVinciArmQtWidget.h>
class QTabWidget;
class QWidget;

class mtsIntuitiveDaVinciQt: public cmnGenericObject
{
    CMN_DECLARE_SERVICES(CMN_NO_DYNAMIC_CREATION, CMN_LOG_ALLOW_DEFAULT);

public:
    mtsIntuitiveDaVinciQt(void);
    ~mtsIntuitiveDaVinciQt();
    void Configure(mtsIntuitiveDaVinci * daVinci);
    void Connect(void);

protected:
    typedef std::map<std::string, mtsIntuitiveDaVinciArmQtWidget *> ArmsType;
    ArmsType Arms;

    class ConnectionType {
    public:
        inline ConnectionType(const std::string & clientComponentName,
                              const std::string & clientInterfaceName,
                              const std::string & serverComponentName,
                              const std::string & serverInterfaceName):
            ClientComponentName(clientComponentName),
            ClientInterfaceName(clientInterfaceName),
            ServerComponentName(serverComponentName),
            ServerInterfaceName(serverInterfaceName)
        {}

        std::string ClientComponentName;
        std::string ClientInterfaceName;
        std::string ServerComponentName;
        std::string ServerInterfaceName;
    };

    typedef std::list<ConnectionType *> ConnectionsType;
    ConnectionsType Connections;

    QTabWidget * TabWidget;
};

CMN_DECLARE_SERVICES_INSTANTIATION(mtsIntuitiveDaVinciQt);

#endif // _mtsIntuitiveDaVinciQt_h
