/****************************************************************************
 *
 * (c) 2009-2020 QGROUNDCONTROL PROJECT <http://www.qgroundcontrol.org>
 *
 * QGroundControl is licensed according to the terms in the file
 * COPYING.md in the root of the source code directory.
 *
 ****************************************************************************/


#pragma once

#include "GPSProvider.h"
#include "RTCM/RTCMMavlink.h"
#include <QGCToolbox.h>

#include <QByteArray>
#include <QString>
#include <QObject>

/**
 ** class GPSManager
 * handles a GPS provider and RTK
 */
class GPSManager : public QGCTool
{
    Q_OBJECT
public:
    GPSManager(QGCApplication* app, QGCToolbox* toolbox);
    ~GPSManager();

    void connectGPS     (const QString& device, const QString& gps_type);
    void disconnectGPS  (void);
    bool connected      (void) const { return _gpsProvider && _gpsProvider->isRunning(); }

public slots:
    /// Forward RTCM binary stream (e.g. TCP caster) to vehicles as MAVLink GPS_RTCM_DATA.
    void injectRtcmData(QByteArray data);

    /// Clear reassembly state for TCP RTCM (call on link connect/disconnect).
    void resetTcpRtcmStream();

signals:
    void onConnect();
    void onDisconnect();
    void surveyInStatus(float duration, float accuracyMM,  double latitude, double longitude, float altitude, bool valid, bool active);
    void satelliteUpdate(int numSats);

private slots:
    void GPSPositionUpdate(GPSPositionMessage msg);
    void GPSSatelliteUpdate(GPSSatelliteMessage msg);

private:
    GPSProvider* _gpsProvider = nullptr;
    RTCMMavlink* _rtcmMavlink = nullptr;

    /// RTCM3 reassembly when TCP sends NMEA + binary + RTCM in one stream.
    QByteArray _tcpRtcmMixBuffer;

    std::atomic_bool _requestGpsStop; ///< signals the thread to quit
};
