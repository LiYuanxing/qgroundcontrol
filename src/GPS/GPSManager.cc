/****************************************************************************
 *
 * (c) 2009-2020 QGROUNDCONTROL PROJECT <http://www.qgroundcontrol.org>
 *
 * QGroundControl is licensed according to the terms in the file
 * COPYING.md in the root of the source code directory.
 *
 ****************************************************************************/


#include "GPSManager.h"
#include "QGCLoggingCategory.h"
#include "QGCApplication.h"
#include "SettingsManager.h"
#include "RTKSettings.h"

namespace {
// RTCM 10403.x CRC-24Q
uint32_t crc24q(const uint8_t* data, size_t len)
{
    uint32_t crc = 0;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (static_cast<uint32_t>(data[i]) << 16U);
        for (int k = 0; k < 8; ++k) {
            crc <<= 1U;
            if (crc & 0x1000000U) {
                crc ^= 0x1864CFBU;
            }
        }
    }
    return crc & 0xFFFFFFU;
}
} // namespace

GPSManager::GPSManager(QGCApplication* app, QGCToolbox* toolbox)
    : QGCTool(app, toolbox)
{
    qRegisterMetaType<GPSPositionMessage>();
    qRegisterMetaType<GPSSatelliteMessage>();
}

GPSManager::~GPSManager()
{
    disconnectGPS();
}

void GPSManager::connectGPS(const QString& device, const QString& gps_type)
{
    RTKSettings* rtkSettings = qgcApp()->toolbox()->settingsManager()->rtkSettings();

    GPSProvider::GPSType type;
    if (gps_type.contains("trimble",  Qt::CaseInsensitive)) {
        type = GPSProvider::GPSType::trimble;
        qCDebug(RTKGPSLog) << "Connecting Trimble device";
    } else if (gps_type.contains("septentrio",  Qt::CaseInsensitive)) {
        type = GPSProvider::GPSType::septentrio;
        qCDebug(RTKGPSLog) << "Connecting Septentrio device";
    } else {
        type = GPSProvider::GPSType::u_blox;
        qCDebug(RTKGPSLog) << "Connecting U-blox device";
    }

    disconnectGPS();
    _requestGpsStop = false;
    _gpsProvider = new GPSProvider(device,
                                   type,
                                   true,    /* enableSatInfo */
                                   rtkSettings->surveyInAccuracyLimit()->rawValue().toDouble(),
                                   rtkSettings->surveyInMinObservationDuration()->rawValue().toInt(),
                                   rtkSettings->useFixedBasePosition()->rawValue().toBool(),
                                   rtkSettings->fixedBasePositionLatitude()->rawValue().toDouble(),
                                   rtkSettings->fixedBasePositionLongitude()->rawValue().toDouble(),
                                   rtkSettings->fixedBasePositionAltitude()->rawValue().toFloat(),
                                   rtkSettings->fixedBasePositionAccuracy()->rawValue().toFloat(),
                                   _requestGpsStop);
    _gpsProvider->start();

    //create RTCM device
    _rtcmMavlink = new RTCMMavlink(*_toolbox);
    _tcpRtcmMixBuffer.clear();

    connect(_gpsProvider, &GPSProvider::RTCMDataUpdate, _rtcmMavlink, &RTCMMavlink::RTCMDataUpdate);

    //test: connect to position update
    connect(_gpsProvider, &GPSProvider::positionUpdate,         this, &GPSManager::GPSPositionUpdate);
    connect(_gpsProvider, &GPSProvider::satelliteInfoUpdate,    this, &GPSManager::GPSSatelliteUpdate);
    connect(_gpsProvider, &GPSProvider::finished,               this, &GPSManager::onDisconnect);
    connect(_gpsProvider, &GPSProvider::surveyInStatus,         this, &GPSManager::surveyInStatus);

    emit onConnect();
}

void GPSManager::disconnectGPS(void)
{
    if (_gpsProvider) {
        _requestGpsStop = true;
        //Note that we need a relatively high timeout to be sure the GPS thread finished.
        if (!_gpsProvider->wait(2000)) {
            qWarning() << "Failed to wait for GPS thread exit. Consider increasing the timeout";
        }
        delete(_gpsProvider);
    }
    if (_rtcmMavlink) {
        delete(_rtcmMavlink);
    }
    _gpsProvider = nullptr;
    _rtcmMavlink = nullptr;
    _tcpRtcmMixBuffer.clear();
}

void GPSManager::resetTcpRtcmStream()
{
    _tcpRtcmMixBuffer.clear();
}

void GPSManager::injectRtcmData(QByteArray data)
{
    if (data.isEmpty()) {
        return;
    }

    if (!_rtcmMavlink) {
        if (!_toolbox) {
            return;
        }
        _rtcmMavlink = new RTCMMavlink(*_toolbox);
        _tcpRtcmMixBuffer.clear();
    }

    _tcpRtcmMixBuffer.append(data);

    while (_tcpRtcmMixBuffer.size() >= 6) {
        const int syncIdx = _tcpRtcmMixBuffer.indexOf(static_cast<char>(0xD3));
        if (syncIdx < 0) {
            if (_tcpRtcmMixBuffer.size() > 4096) {
                _tcpRtcmMixBuffer.clear();
            }
            break;
        }
        if (syncIdx > 0) {
            _tcpRtcmMixBuffer.remove(0, syncIdx);
        }

        if (_tcpRtcmMixBuffer.size() < 3) {
            break;
        }

        const uint8_t* const p = reinterpret_cast<const uint8_t*>(_tcpRtcmMixBuffer.constData());
        if ((p[1] & 0xFCU) != 0U) {
            _tcpRtcmMixBuffer.remove(0, 1);
            continue;
        }

        const unsigned payloadLen = (static_cast<unsigned>(p[1] & 0x03U) << 8) | static_cast<unsigned>(p[2]);
        if (payloadLen > 1023U) {
            _tcpRtcmMixBuffer.remove(0, 1);
            continue;
        }

        const unsigned frameLen = 3U + payloadLen + 3U;
        if (_tcpRtcmMixBuffer.size() < static_cast<int>(frameLen)) {
            break;
        }

        const uint32_t crcExpected = crc24q(p, 3U + payloadLen);
        const uint32_t crcRx =
            (static_cast<uint32_t>(p[frameLen - 3]) << 16) |
            (static_cast<uint32_t>(p[frameLen - 2]) << 8)  |
            static_cast<uint32_t>(p[frameLen - 1]);
        if (crcExpected != crcRx) {
            _tcpRtcmMixBuffer.remove(0, 1);
            continue;
        }

        const QByteArray frame(reinterpret_cast<const char*>(p), static_cast<int>(frameLen));

        _rtcmMavlink->RTCMDataUpdate(frame);
        _tcpRtcmMixBuffer.remove(0, static_cast<int>(frameLen));
    }
}


void GPSManager::GPSPositionUpdate(GPSPositionMessage msg)
{
    qCDebug(RTKGPSLog) << QString("GPS: got position update: alt=%1, long=%2, lat=%3").arg(msg.position_data.altitude_msl_m).arg(msg.position_data.longitude_deg).arg(msg.position_data.latitude_deg);
}
void GPSManager::GPSSatelliteUpdate(GPSSatelliteMessage msg)
{
    qCDebug(RTKGPSLog) << QString("GPS: got satellite info update, %1 satellites").arg((int)msg.satellite_data.count);
    emit satelliteUpdate(msg.satellite_data.count);
}
