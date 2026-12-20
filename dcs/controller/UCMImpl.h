/*
 * UCMImpl.h
 *
 *  Created on: Aug 26, 2015
 *      Author: dupes
 *      Modifier: Midrar Adham
 */

#ifndef SAMPLE2_SAMPLE2_UCMIMPL_H_
#define SAMPLE2_SAMPLE2_UCMIMPL_H_

#include <cta2045/processmessage/IUCM.h>
#include <cta2045/device/message/Message.h>

#include <atomic>
#include <functional>
#include "GridRefresh.h"
#include "CommunicationHealth.h"
#include <condition_variable>

#include <mutex>

#include <ctime>

#include <string>


using namespace std;

class UCMImpl : public cea2045::IUCM
{
private:
	CommunicationHealth m_health;
	std::function<bool()> restoreBaud;
	std::atomic<unsigned> peerResets{0};
	unsigned portRetries = 0;
	PortState lastPortState = PortState::Ready;
	void invalidatePeer();
	mutex m_commodityLogMutex;
    mutex m_startupInfoMutex;
    string m_publicDeviceInfo;
    string m_startupSetpoints = ",not_requested,,,,";
    bool m_collectStartupSetpoints = true;
    int m_offsetSupport = -1;
    unsigned m_offsetRevision = 0;
    void savePublicDeviceInfo();
    void captureStartupSetpoints(unsigned char code, unsigned short deviceType,
        unsigned char units, unsigned short first, const string& second);
	bool m_commodityRowPending = false;


public:
	explicit UCMImpl(std::function<bool()> restoreDefaultBaud = {});
	bool takeSilenceReset() override;
	void portChanged(PortState state) override;
	unsigned resetGeneration() const { return peerResets.load(); }
	virtual CommunicationHealth::Time communicationTime() const { return CommunicationHealth::Clock::now(); }
    int offsetSupport(unsigned* revision = nullptr)
    {
        lock_guard<mutex> guard(m_startupInfoMutex);
        if (revision) *revision = m_offsetRevision;
        return m_offsetSupport;
    }
    void finishStartupSetpoints(const string& status);
	virtual ~UCMImpl();

	void finishCommunication() const { m_health.finish(communicationTime()); }
	unsigned recoveryGeneration() const override { return m_health.recoveryGeneration(); }
	void invalidateCapabilities() override;
	void observeCommunication(cea2045::CommunicationSignal signal) override
	{
		const unsigned before = recoveryGeneration();
		m_health.observe(signal, communicationTime());
		if (before != recoveryGeneration()) invalidateCapabilities();
	}
	virtual bool isMessageTypeSupported(cea2045::MessageTypeCode messageType);
	virtual cea2045::MaxPayloadLengthCode getMaxPayload();

	virtual void processMaxPayloadResponse(cea2045::MaxPayloadLengthCode maxPayload);
	virtual void processDeviceInfoResponse(cea2045::cea2045DeviceInfoResponse *message);
	void processSetCapabilityBitmapResponse(cea2045::cea2045IntermediateResponse *message) override;
	static string describeCommodityUpdate(const cea2045::CommodityUpdate& update);
	void processIndividualCommodity(cea2045::cea2045CommodityResponse*, int) override;
	virtual void processCommodityResponse(cea2045::cea2045CommodityResponse *message);
	virtual void processSetEnergyPriceResponse(cea2045::cea2045IntermediateResponse *message) {};
	virtual void processSetTemperatureOffsetResponse(cea2045::cea2045IntermediateResponse *message) {};
	virtual void processGetTemperatureOffsetResponse(cea2045::cea2045GetTemperateOffsetResponse *message) {};
    virtual void processTemperatureOffsetPayload(const unsigned char* payload, unsigned short length);
	virtual void processRawSetpointsReply(const unsigned char* payload, unsigned short length);
	virtual void processSetSetpointsResponse(cea2045::cea2045IntermediateResponse *message);
	virtual void processGetSetpointsResponse(cea2045::cea2045GetSetpointsResponse1 *message);
	virtual void processGetSetpointsResponse(cea2045::cea2045GetSetpointsResponse2 *message);
	void processStartCyclingResponse(cea2045::cea2045IntermediateResponse *message) override;
	void processTerminateCyclingResponse(cea2045::cea2045IntermediateResponse *message) override;
	void processPreferenceReply(const unsigned char* payload, unsigned short length) override;
	void processActivationReply(const unsigned char* payload, unsigned short length) override;
	void processTierReply(const unsigned char* payload, unsigned short length) override;
	void processEfficiencyReply(const unsigned char* payload, unsigned short length) override;
	void processAmbiguousLoadUpStatus(const unsigned char* payload) override;
	virtual void processSetAdvancedLoadUpResponse(cea2045::cea2045IntermediateResponse *message);
	virtual void processGetAdvancedLoadUpResponse(
		cea2045::cea2045GetAdvancedLoadUpResponse *message,
		unsigned short payloadLength);
	virtual void processGetPresentTemperatureResponse(cea2045::cea2045GetPresentTemperatureResponse *message);
	virtual void processPresentTemperatureStatus(int code, unsigned short length, bool malformed);
	void processGetUTCTimeResponse(cea2045::cea2045GetUTCTimeResponse *message) override;
	void processSetUTCTimeResponse(cea2045::cea2045IntermediateResponse *message) override;
	virtual void processAckReceived(cea2045::MessageCode messageCode);
	virtual void processNakReceived(cea2045::LinkLayerNakCode nak, cea2045::MessageCode messageCode);

	virtual void processAppAckReceived(cea2045::cea2045Basic *message);
	virtual void processAppNakReceived(cea2045::cea2045Basic *message);
	void processAppNakSent(unsigned char rejectedOpcode, unsigned char reason, bool sent) override;
	virtual void processOperationalStateReceived(cea2045::cea2045Basic *message);
	void processMatchedOperationalState(unsigned char state) override;
	GridRefresh grid;
	std::atomic<bool> stopService{false};
	std::atomic<bool> restart{false};
	bool supportsReboot() const override { return true; }
	void processReboot(unsigned char type, bool inbound, bool acknowledged) override;
	void processSleepWake(bool sleep, bool sent, GridRefresh::Clock::time_point received) override;
	virtual void processAppCustomerOverride(cea2045::cea2045Basic *message);
	virtual void processIncompleteMessage(const unsigned char *buffer, unsigned int numBytes);
};

#endif /* SAMPLE2_SAMPLE2_UCMIMPL_H_ */
