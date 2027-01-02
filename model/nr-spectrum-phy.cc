// Copyright (c) 2020 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#include "nr-spectrum-phy.h"

#include "nr-chunk-processor.h"
#include "nr-gnb-net-device.h"
#include "nr-gnb-phy.h"
#include "nr-lte-mi-error-model.h"
#include "nr-radio-bearer-tag.h"
#include "nr-ue-net-device.h"
#include "nr-ue-phy.h"
#include "ntn/nr-ntn-doppler-model.h"
#include "ntn/nr-ntn-timing-advance.h"

#include "ns3/boolean.h"
#include "ns3/double.h"
#include "ns3/matrix-based-channel-model.h"
#include "ns3/node.h"
#include "ns3/trace-source-accessor.h"

#include <algorithm>
#include <numeric>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrSpectrumPhy");
NS_OBJECT_ENSURE_REGISTERED(NrSpectrumPhy);

std::ostream&
operator<<(std::ostream& os, const enum NrSpectrumPhy::State state)
{
    switch (state)
    {
    case NrSpectrumPhy::TX:
        os << "TX";
        break;
    case NrSpectrumPhy::RX_DL_CTRL:
        os << "RX_DL_CTRL";
        break;
    case NrSpectrumPhy::RX_UL_CTRL:
        os << "RX_UL_CTRL";
        break;
    case NrSpectrumPhy::CCA_BUSY:
        os << "CCA_BUSY";
        break;
    case NrSpectrumPhy::RX_DATA:
        os << "RX_DATA";
        break;
    case NrSpectrumPhy::IDLE:
        os << "IDLE";
        break;
    case NrSpectrumPhy::RX_UL_SRS:
        os << "RX_UL_SRS";
        break;
    default:
        NS_ABORT_MSG("Unknown state.");
    }
    return os;
}

NrSpectrumPhy::NrSpectrumPhy()
    : SpectrumPhy()
{
    NS_LOG_FUNCTION(this);
    m_interferenceData = CreateObject<NrInterference>();
    m_interferenceCtrl = CreateObject<NrInterference>();
    m_random = CreateObject<UniformRandomVariable>();
    m_random->SetAttribute("Min", DoubleValue(0.0));
    m_random->SetAttribute("Max", DoubleValue(1.0));
}

NrSpectrumPhy::~NrSpectrumPhy()
{
}

void
NrSpectrumPhy::DoDispose()
{
    NS_LOG_FUNCTION(this);
    if (m_endRxDataEvent.IsPending())
    {
        Simulator::Cancel(m_endRxDataEvent);
    }
    if (m_endRxCtrlEvent.IsPending())
    {
        Simulator::Cancel(m_endRxCtrlEvent);
    }
    if (m_endRxSrsEvent.IsPending())
    {
        Simulator::Cancel(m_endRxSrsEvent);
    }
    if (m_endRxCsiRsEvent.IsPending())
    {
        Simulator::Cancel(m_endRxCsiRsEvent);
    }
    if (m_checkCsiImEvent.IsPending())
    {
        Simulator::Cancel(m_checkCsiImEvent);
    }
    if (m_endRxCsiImEvent.IsPending())
    {
        Simulator::Cancel(m_endRxCsiImEvent);
    }
    m_endRxCsiRsEvent = EventId();
    m_checkCsiImEvent = EventId();
    m_endRxCsiImEvent = EventId();
    m_activeCsiRsSignal = nullptr;
    m_activeCsiImSignal = nullptr;
    for (auto& ev : m_deferredRxEvents)
    {
        if (ev.IsPending())
        {
            Simulator::Cancel(ev);
        }
    }
    m_deferredRxEvents.clear();
    for (auto& ev : m_endTxEvents)
    {
        if (ev.IsPending())
        {
            Simulator::Cancel(ev);
        }
    }
    m_endTxEvents.clear();
    m_activeTransmissions = 0;
    if (m_checkIfIsIdleEvent.IsPending())
    {
        Simulator::Cancel(m_checkIfIsIdleEvent);
    }
    m_busyTimeEnds = Seconds(0);
    m_activeRxDataSignals.clear();
    m_activeRxCtrlSignals.clear();
    m_activeRxSrsSignals.clear();
    m_transportBlocks.clear();
    m_pendingTbArmTimes.clear();
    m_activeRxTransportBlocks.clear();
    m_activeRxTbArmTimes.clear();
    m_deferredNdiHarqResets.clear();
    m_harqPhyModule.ClearAllHarqBuffers();
    m_isEvaluatingEndRxData = false;
    m_feederSwitchoverEpoch = 0;
    m_lastFeederSwitchoverTime = Time::Min();

    if (m_channel)
    {
        m_channel->Dispose();
    }

    m_channel = nullptr;

    if (m_interferenceData)
    {
        m_interferenceData->Dispose();
    }

    if (m_interferenceCtrl)
    {
        m_interferenceCtrl->Dispose();
    }

    if (m_interferenceSrs)
    {
        m_interferenceSrs->Dispose();
        m_interferenceSrs = nullptr;
    }

    if (m_interferenceCsiRs)
    {
        m_interferenceCsiRs->Dispose();
        m_interferenceCsiRs = nullptr;
    }

    if (m_interferenceCsiIm)
    {
        m_interferenceCsiIm->Dispose();
        m_interferenceCsiIm = nullptr;
    }

    m_interferenceData = nullptr;
    m_interferenceCtrl = nullptr;
    m_mobility = nullptr;
    m_phy = nullptr;
    m_rxSpectrumModel = nullptr;
    m_txPsd = nullptr;

    m_phyRxDataEndOkCallback = MakeNullCallback<void, const Ptr<Packet>&>();
    m_phyDlHarqFeedbackCallback = MakeNullCallback<void, const DlHarqInfo&>();
    m_phyUlHarqFeedbackCallback = MakeNullCallback<void, const UlHarqInfo&>();
    m_phyRxPssCallback = MakeNullCallback<void, uint16_t, const Ptr<SpectrumValue>&>();
    // The device and this callback both refer back to the NetDevice owning this spectrum PHY.
    // Release them to break the reference cycle.
    m_phyRxCtrlEndOkCallback = nullptr;
    m_device = nullptr;

    SpectrumPhy::DoDispose();
}

TypeId
NrSpectrumPhy::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrSpectrumPhy")
            .SetParent<SpectrumPhy>()
            .AddConstructor<NrSpectrumPhy>()
            .AddAttribute("DataErrorModelEnabled",
                          "Activate/Deactivate the error model of data (TBs of PDSCH and PUSCH) "
                          "[by default is active].",
                          BooleanValue(true),
                          MakeBooleanAccessor(&NrSpectrumPhy::SetDataErrorModelEnabled),
                          MakeBooleanChecker())
            .AddAttribute("ErrorModelType",
                          "Default type of the Error Model to apply to TBs of PDSCH and PUSCH",
                          TypeIdValue(NrLteMiErrorModel::GetTypeId()),
                          MakeTypeIdAccessor(&NrSpectrumPhy::SetErrorModelType),
                          MakeTypeIdChecker())
            .AddAttribute(
                "UnlicensedMode",
                "Activate/Deactivate unlicensed mode in which energy detection is performed"
                " and PHY state machine has an additional state CCA_BUSY.",
                BooleanValue(false),
                MakeBooleanAccessor(&NrSpectrumPhy::SetUnlicensedMode),
                MakeBooleanChecker())
            .AddAttribute("CcaMode1Threshold",
                          "The energy of a received signal should be higher than "
                          "this threshold (dbm) to allow the PHY layer to declare CCA BUSY state.",
                          DoubleValue(-62.0),
                          MakeDoubleAccessor(&NrSpectrumPhy::SetCcaMode1Threshold,
                                             &NrSpectrumPhy::GetCcaMode1Threshold),
                          MakeDoubleChecker<double>())
            .AddAttribute(
                "NumAntennaPanel",
                "number of panels to install on UE/ gNB device",
                UintegerValue(1),
                MakeUintegerAccessor(&NrSpectrumPhy::SetNumPanels, &NrSpectrumPhy::GetNumPanels),
                MakeUintegerChecker<uint8_t>())
            .AddAttribute("MaxTaResidualTolerance",
                          "Maximum arrival-time difference tolerated across simultaneous multi-UE "
                          "UL receptions (e.g., OFDM cyclic prefix duration in NTN; 0 = exact).",
                          TimeValue(Time(0)),
                          MakeTimeAccessor(&NrSpectrumPhy::m_maxTaResidualTolerance),
                          MakeTimeChecker(Time(0)))
            .AddTraceSource("RxPacketTraceGnb",
                            "The no. of packets received and transmitted by the Base Station",
                            MakeTraceSourceAccessor(&NrSpectrumPhy::m_rxPacketTraceGnb),
                            "ns3::RxPacketTraceParams::TracedCallback")
            .AddTraceSource("TxPacketTraceGnb",
                            "Traces when the packet is being transmitted by the Base Station",
                            MakeTraceSourceAccessor(&NrSpectrumPhy::m_txPacketTraceGnb),
                            "ns3::GnbPhyPacketCountParameter::TracedCallback")
            .AddTraceSource("RxPacketTraceUe",
                            "The no. of packets received and transmitted by the User Device",
                            MakeTraceSourceAccessor(&NrSpectrumPhy::m_rxPacketTraceUe),
                            "ns3::RxPacketTraceParams::TracedCallback")
            .AddTraceSource(
                "ChannelOccupied",
                "This traced callback is triggered every time that the channel is occupied",
                MakeTraceSourceAccessor(&NrSpectrumPhy::m_channelOccupied),
                "ns3::Time::TracedCallback")
            .AddTraceSource("TxDataTrace",
                            "Indicates when the channel is being occupied by a data transmission",
                            MakeTraceSourceAccessor(&NrSpectrumPhy::m_txDataTrace),
                            "ns3::Time::TracedCallback")
            .AddTraceSource("TxCtrlTrace",
                            "Indicates when the channel is being occupied by a ctrl transmission",
                            MakeTraceSourceAccessor(&NrSpectrumPhy::m_txCtrlTrace),
                            "ns3::Time::TracedCallback")
            .AddTraceSource("RxDataTrace",
                            "Indicates the reception of data from this cell (reporting the rxPsd "
                            "without interferences)",
                            MakeTraceSourceAccessor(&NrSpectrumPhy::m_rxDataTrace),
                            "ns3::RxDataTracedCallback::TracedCallback")
            .AddTraceSource("DlDataSnrTrace",
                            "Report the SNR computed for each TB in DL",
                            MakeTraceSourceAccessor(&NrSpectrumPhy::m_dlDataSnrTrace),
                            "ns3::NrSpectrumPhy::DataSnrTracedCallback")
            .AddTraceSource("DlCtrlPathloss",
                            "Pathloss calculated for CTRL",
                            MakeTraceSourceAccessor(&NrSpectrumPhy::m_dlCtrlPathlossTrace),
                            "ns3::NrSpectrumPhy::DlPathlossTrace")
            .AddTraceSource("DlDataPathloss",
                            "Pathloss calculated for CTRL",
                            MakeTraceSourceAccessor(&NrSpectrumPhy::m_dlDataPathlossTrace),
                            "ns3::NrSpectrumPhy::DlPathlossTrace");
    return tid;
}

NrSpectrumPhy::State
NrSpectrumPhy::GetState() const
{
    return m_state;
}

Ptr<UniformRandomVariable>
NrSpectrumPhy::GetErrorModelRv() const
{
    return m_random;
}

Ptr<NrPhy>
NrSpectrumPhy::GetNrPhy() const
{
    return m_phy;
}

Time
NrSpectrumPhy::GetFirstRxStart() const
{
    return m_firstRxStart;
}

void
NrSpectrumPhy::SetFirstRxStart(Time startTime)
{
    m_firstRxStart = startTime;
}

Time
NrSpectrumPhy::GetFirstRxDuration() const
{
    return m_firstRxDuration;
}

void
NrSpectrumPhy::SetFirstRxDuration(Time duration)
{
    m_firstRxDuration = duration;
    m_firstRxNominalDuration = duration;
}

void
NrSpectrumPhy::IncrementActiveTransmissions()
{
    m_activeTransmissions++;
}

void
NrSpectrumPhy::NotifyRxDataTrace(const SfnSf& sfn,
                                 Ptr<const SpectrumValue> spectrumValue,
                                 const Time& duration,
                                 uint16_t bwpId,
                                 uint16_t cellId) const
{
    m_rxDataTrace(sfn, spectrumValue, duration, bwpId, cellId);
}

void
NrSpectrumPhy::NotifyTxCtrlTrace(Time duration) const
{
    m_txCtrlTrace(duration);
}

void
NrSpectrumPhy::NotifyTxDataTrace(Time duration) const
{
    m_txDataTrace(duration);
}

// set callbacks

void
NrSpectrumPhy::SetPhyRxDataEndOkCallback(const NrPhyRxDataEndOkCallback& c)
{
    NS_LOG_FUNCTION(this);
    m_phyRxDataEndOkCallback = c;
}

void
NrSpectrumPhy::SetPhyRxCtrlEndOkCallback(const NrPhyRxCtrlEndOkCallback& c)
{
    NS_LOG_FUNCTION(this);
    m_phyRxCtrlEndOkCallback = c;
}

void
NrSpectrumPhy::SetPhyRxPssCallback(const NrPhyRxPssCallback& c)
{
    NS_LOG_FUNCTION(this);
    m_phyRxPssCallback = c;
}

void
NrSpectrumPhy::SetPhyDlHarqFeedbackCallback(const NrPhyDlHarqFeedbackCallback& c)
{
    NS_LOG_FUNCTION(this);
    m_phyDlHarqFeedbackCallback = c;
}

void
NrSpectrumPhy::SetPhyUlHarqFeedbackCallback(const NrPhyUlHarqFeedbackCallback& c)
{
    NS_LOG_FUNCTION(this);
    m_phyUlHarqFeedbackCallback = c;
}

// inherited from SpectrumPhy
void
NrSpectrumPhy::SetDevice(Ptr<NetDevice> d)
{
    NS_LOG_FUNCTION(this << d);
    m_device = d;
    // It would be appropriate that the creation of interference for SRS is in the constructor.
    // But, in the constructor since the device is yet not configured we don't know if we
    // need or not to create the interference object for SRS. It should be only created at gNBs, and
    // not at UEs. That is why we postpone the creation to the moment of setting the device.
    // The other option would be to pass the device as a parameter to the constructor of the
    // NrSpectrumPhy. But since NrSpectrumPhy inherits this SetDevice function from SpectrumPhy
    // class, so passing also device as a parameter to constructor would create a more complicate
    // interface.

    if (m_isGnb)
    {
        m_interferenceSrs = CreateObject<NrInterference>();
        m_interferenceSrs->TraceConnectWithoutContext(
            "SnrPerProcessedChunk",
            MakeCallback(&NrSpectrumPhy::UpdateSrsSnrPerceived, this));
    }
    else
    {
        m_interferenceCsiRs = CreateObject<NrInterference>();
        m_interferenceCsiIm = CreateObject<NrInterference>();
        m_interferenceData->TraceConnectWithoutContext(
            "SnrPerProcessedChunk",
            MakeCallback(&NrSpectrumPhy::ReportWbDlDataSnrPerceived, this));
    }
}

Ptr<NetDevice>
NrSpectrumPhy::GetDevice() const
{
    return m_device;
}

void
NrSpectrumPhy::SetMobility(Ptr<MobilityModel> m)
{
    NS_LOG_FUNCTION(this << m);
    m_mobility = m;
}

Ptr<MobilityModel>
NrSpectrumPhy::GetMobility() const
{
    return m_mobility;
}

void
NrSpectrumPhy::SetChannel(Ptr<SpectrumChannel> c)
{
    NS_LOG_FUNCTION(this << c);
    m_channel = c;
}

Ptr<SpectrumChannel>
NrSpectrumPhy::GetChannel() const
{
    return m_channel;
}

Ptr<const SpectrumModel>
NrSpectrumPhy::GetRxSpectrumModel() const
{
    return m_rxSpectrumModel;
}

Ptr<Object>
NrSpectrumPhy::GetAntenna() const
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT_MSG(m_numPanels == m_antennaPanels.size(), "mismatch of number of Panels");

    return m_antennaPanels.at(m_activePanelIndex);
}

Ptr<Object>
NrSpectrumPhy::GetPanelByIndex(const uint8_t index) const
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT_MSG(m_numPanels == m_antennaPanels.size(), "mismatch of number of Panels");
    return m_antennaPanels.at(index);
}

void
NrSpectrumPhy::SetNumPanels(const uint8_t numPanel)
{
    m_numPanels = numPanel;
}

uint8_t
NrSpectrumPhy::GetNumPanels() const
{
    return m_numPanels;
}

// set/get attributes

void
NrSpectrumPhy::SetBeamManager(Ptr<BeamManager> b)
{
    NS_LOG_FUNCTION(this << b);
    m_beamManagers.resize(1);
    m_beamManagers[0] = b;
}

void
NrSpectrumPhy::AddBeamManager(Ptr<BeamManager> b)
{
    NS_LOG_FUNCTION(this << b);
    m_beamManagers.emplace_back(b);
}

Ptr<BeamManager>
NrSpectrumPhy::GetBeamManager()
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT_MSG(m_numPanels == m_antennaPanels.size(), "mismatch of number of Panels");
    if (!m_beamManagers.empty())
    {
        return m_beamManagers.at(m_activePanelIndex);
    }
    return nullptr;
}

void
NrSpectrumPhy::ConfigPanelsBearingAngles()
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT_MSG(m_numPanels == m_antennaPanels.size(), "mismatch of number of Panels");

    auto firstPanelBearingAngleRad =
        (DynamicCast<UniformPlanarArray>(m_antennaPanels[0]))->GetAlpha();

    for (auto i = 0; i < m_numPanels; i++)
    {
        m_antennaPanels[i]->GetObject<UniformPlanarArray>()->SetAlpha(
            CircularBearingAnglesForPanels(firstPanelBearingAngleRad, i));
    }
}

void
NrSpectrumPhy::ConfigPanelsBearingAngles(double firstPanelBearingAngleRad)
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT_MSG(m_numPanels == m_antennaPanels.size(), "mismatch of number of Panels");

    for (auto i = 0; i < m_numPanels; i++)
    {
        m_antennaPanels[i]->GetObject<UniformPlanarArray>()->SetAlpha(
            CircularBearingAnglesForPanels(firstPanelBearingAngleRad, i));
    }
}

double
NrSpectrumPhy::CircularBearingAnglesForPanels(double firstPanelBearingAngleRad,
                                              uint8_t panelIndex) const
{
    // to cover 360 based on number of ue antenna panels
    return firstPanelBearingAngleRad + 2 * M_PI * (panelIndex) / m_numPanels;
}

void
NrSpectrumPhy::SetErrorModel(Ptr<NrErrorModel> em)
{
    NS_LOG_FUNCTION(this << em);
    m_errorModel = em;
}

Ptr<NrErrorModel>
NrSpectrumPhy::GetErrorModel() const
{
    return m_errorModel;
}

void
NrSpectrumPhy::EnableDlDataPathlossTrace()
{
    NS_LOG_FUNCTION(this);
    m_enableDlDataPathlossTrace = true;
}

void
NrSpectrumPhy::EnableDlCtrlPathlossTrace()
{
    NS_LOG_FUNCTION(this);
    m_enableDlCtrlPathlossTrace = true;
}

void
NrSpectrumPhy::SetRnti(uint16_t rnti)
{
    NS_LOG_FUNCTION(this << rnti);
    m_rnti = rnti;
    m_hasRnti = true;
}

uint16_t
NrSpectrumPhy::GetRnti() const
{
    return m_rnti;
}

void
NrSpectrumPhy::SetCcaMode1Threshold(double thresholdDBm)
{
    NS_LOG_FUNCTION(this << thresholdDBm);
    // convert dBm to Watt
    m_ccaMode1ThresholdW = (std::pow(10.0, thresholdDBm / 10.0)) / 1000.0;
}

double
NrSpectrumPhy::GetCcaMode1Threshold() const
{
    // convert Watt to dBm
    return 10.0 * std::log10(m_ccaMode1ThresholdW * 1000.0);
}

void
NrSpectrumPhy::SetUnlicensedMode(bool unlicensedMode)
{
    NS_LOG_FUNCTION(this << unlicensedMode);
    m_unlicensedMode = unlicensedMode;
}

void
NrSpectrumPhy::SetDataErrorModelEnabled(bool dataErrorModelEnabled)
{
    NS_LOG_FUNCTION(this << dataErrorModelEnabled);
    m_dataErrorModelEnabled = dataErrorModelEnabled;
}

void
NrSpectrumPhy::SetErrorModelType(TypeId errorModelType)
{
    NS_LOG_FUNCTION(this << errorModelType.GetName());
    m_errorModelType = errorModelType;
}

// other

void
NrSpectrumPhy::SetNoisePowerSpectralDensity(const Ptr<const SpectrumValue>& noisePsd)
{
    NS_LOG_FUNCTION(this << noisePsd);
    NS_ASSERT(noisePsd);
    const bool spectrumModelChanged =
        m_rxSpectrumModel && (m_rxSpectrumModel != noisePsd->GetSpectrumModel());

    AbortActiveRx();
    // m_interferenceData->SetNoisePowerSpectralDensity() calls EraseEvents(), clearing all
    // CCA energy history; cancel any pending CCA-idle timer unconditionally (including while TX
    // entered from CCA_BUSY) so a subsequent EndTx() -> MaybeCcaBusy() cannot abort.
    if (m_checkIfIsIdleEvent.IsPending())
    {
        m_checkIfIsIdleEvent.Cancel();
    }
    m_busyTimeEnds = Seconds(0);
    if (m_state == CCA_BUSY)
    {
        ChangeState(IDLE, Seconds(0));
    }
    if (spectrumModelChanged)
    {
        m_transportBlocks.clear();
        m_pendingTbArmTimes.clear();
        if (m_state == TX)
        {
            AbortActiveTx();
        }
    }

    m_rxSpectrumModel = noisePsd->GetSpectrumModel();
    m_interferenceData->SetNoisePowerSpectralDensity(noisePsd);
    m_interferenceCtrl->SetNoisePowerSpectralDensity(noisePsd);
    if (m_interferenceSrs)
    {
        m_interferenceSrs->SetNoisePowerSpectralDensity(noisePsd);
    }
    if (m_interferenceCsiRs)
    {
        m_interferenceCsiRs->SetNoisePowerSpectralDensity(noisePsd);
        m_interferenceCsiIm->SetNoisePowerSpectralDensity(noisePsd);
    }
}

void
NrSpectrumPhy::SetTxPowerSpectralDensity(const Ptr<SpectrumValue>& TxPsd)
{
    NS_LOG_FUNCTION(this << TxPsd);
    m_txPsd = TxPsd;
}

Ptr<const SpectrumValue>
NrSpectrumPhy::GetTxPowerSpectralDensity()
{
    return m_txPsd;
}

Ptr<MatrixBasedChannelModel::Complex3DVector>
NrSpectrumPhy::CreateSpectrumChannelMatrix(const Ptr<SpectrumSignalParameters> params) const
{
    auto txAntenna = DynamicCast<PhasedArrayModel>(params->txPhy->GetAntenna());
    auto rxAntenna = DynamicCast<PhasedArrayModel>(GetAntenna());
    NS_ABORT_MSG_UNLESS(txAntenna && rxAntenna, "Only phased antenna array models are supported.");

    auto txAntennaPorts = txAntenna->GetNumPorts();
    auto rxAntennaPorts = rxAntenna->GetNumPorts();
    NS_ASSERT_MSG(txAntennaPorts == 1 && rxAntennaPorts == 1,
                  "The conversion only fits to a single antenna port in Tx and Rx");

    Ptr<const SpectrumValue> rxPsd = params->psd;
    uint32_t nRb = rxPsd->GetValuesN();
    Ptr<MatrixBasedChannelModel::Complex3DVector> channelSpct =
        Create<MatrixBasedChannelModel::Complex3DVector>(rxAntennaPorts, txAntennaPorts, nRb);
    auto rxRb = rxPsd->ConstValuesBegin();
    size_t iRb = 0;
    while (rxRb != rxPsd->ConstValuesEnd())
    {
        if (*rxRb != 0.0)
        {
            auto sqrtvit = sqrt(*rxRb);
            for (size_t u = 0; u < rxAntennaPorts; u++)
            {
                for (size_t s = 0; s < txAntennaPorts; s++)
                {
                    channelSpct->Elem(u, s, iRb) = sqrtvit;
                }
            }
        }
        rxRb++;
        iRb++;
    }
    return channelSpct;
}

void
NrSpectrumPhy::StartRx(Ptr<SpectrumSignalParameters> params)
{
    NS_LOG_FUNCTION(this);
    Ptr<const SpectrumValue> rxPsd = params->psd;
    Time duration = params->duration;
    NS_LOG_INFO("Start receiving signal: " << params->psd << " duration= " << duration);

    // all-zero psd is out-of-range
    if (std::count(rxPsd->ConstValuesBegin(), rxPsd->ConstValuesEnd(), 0.0) == rxPsd->GetValuesN())
    {
        NS_LOG_INFO("Received all-zero psd, ignoring signal.");
        return;
    }

    if (!m_rxSpectrumModel || rxPsd->GetSpectrumModel() != m_rxSpectrumModel)
    {
        NS_LOG_INFO("Dropping signal whose SpectrumModel does not match receiver SpectrumModel.");
        return;
    }

    // phased-array mimo expects a channel
    if (!params->spectrumChannelMatrix &&
        GetSpectrumChannel()->GetPhasedArraySpectrumPropagationLossModel())
    {
        params->spectrumChannelMatrix = CreateSpectrumChannelMatrix(params);
    }

    Ptr<NrSpectrumSignalParametersDataFrame> nrDataRxParams =
        DynamicCast<NrSpectrumSignalParametersDataFrame>(params);

    Ptr<NrSpectrumSignalParametersDlCtrlFrame> dlCtrlRxParams =
        DynamicCast<NrSpectrumSignalParametersDlCtrlFrame>(params);

    Ptr<NrSpectrumSignalParametersUlCtrlFrame> ulCtrlRxParams =
        DynamicCast<NrSpectrumSignalParametersUlCtrlFrame>(params);

    Ptr<NrSpectrumSignalParametersCsiRs> csiRsRxParams =
        DynamicCast<NrSpectrumSignalParametersCsiRs>(params);

    // Discard pre-switchover bursts that were still in flight on the previous gateway's two-hop
    // propagation delay when a transparent feeder-link switchover occurred (3GPP TR 38.821
    // Sec. 5.1, Sec. 6.2.1). Without this check, switching to a closer gateway allows newer
    // post-switchover bursts to overtake older pre-switchover bursts still queued in the channel.
    auto isStalePreSwitchoverSignal = [this](Ptr<SpectrumPhy> txPhy,
                                             Time txTime,
                                             uint64_t signalEpoch) -> bool {
        if (txTime == Time::Min())
        {
            return false;
        }
        Ptr<NrSpectrumPhy> txSpecPhy = DynamicCast<NrSpectrumPhy>(txPhy);
        if (txSpecPhy && signalEpoch < txSpecPhy->GetFeederSwitchoverEpoch())
        {
            return true;
        }
        if (m_lastFeederSwitchoverTime != Time::Min() && txTime < m_lastFeederSwitchoverTime)
        {
            return true;
        }
        if (txSpecPhy && txSpecPhy->GetLastFeederSwitchoverTime() != Time::Min() &&
            txTime < txSpecPhy->GetLastFeederSwitchoverTime())
        {
            return true;
        }
        return false;
    };

    if ((nrDataRxParams && isStalePreSwitchoverSignal(nrDataRxParams->txPhy,
                                                      nrDataRxParams->txTime,
                                                      nrDataRxParams->feederSwitchoverEpoch)) ||
        (dlCtrlRxParams && isStalePreSwitchoverSignal(dlCtrlRxParams->txPhy,
                                                      dlCtrlRxParams->txTime,
                                                      dlCtrlRxParams->feederSwitchoverEpoch)) ||
        (ulCtrlRxParams && isStalePreSwitchoverSignal(ulCtrlRxParams->txPhy,
                                                      ulCtrlRxParams->txTime,
                                                      ulCtrlRxParams->feederSwitchoverEpoch)) ||
        (csiRsRxParams && isStalePreSwitchoverSignal(csiRsRxParams->txPhy,
                                                     csiRsRxParams->txTime,
                                                     csiRsRxParams->feederSwitchoverEpoch)))
    {
        NS_LOG_INFO("Dropping stale pre-switchover transparent feeder-link signal");
        return;
    }

    auto populateNtnSignalParams = [this](Ptr<SpectrumPhy> txPhy,
                                          double& residualCfoHz,
                                          double& subcarrierSpacingHz,
                                          double& feederSnrLinear) {
        Ptr<NrSpectrumPhy> txSpecPhy = DynamicCast<NrSpectrumPhy>(txPhy);
        Ptr<const MobilityModel> txMob = txPhy ? txPhy->GetMobility() : nullptr;
        Ptr<const MobilityModel> rxMob = GetMobility();

        // Populate NTN residual Doppler CFO & subcarrier spacing if a Doppler model is attached
        Ptr<NrNtnDopplerModel> dopplerModel =
            m_ntnDopplerModel ? m_ntnDopplerModel
                              : (txSpecPhy ? txSpecPhy->GetNtnDopplerModel() : nullptr);
        if (dopplerModel && residualCfoHz == 0.0 && txMob && rxMob)
        {
            residualCfoHz = dopplerModel->ComputeResidualCfoHz(txMob, rxMob);
        }
        if (subcarrierSpacingHz <= 0.0)
        {
            if (m_phy)
            {
                subcarrierSpacingHz = static_cast<double>(m_phy->GetSubcarrierSpacing());
            }
            else if (txSpecPhy && txSpecPhy->GetPhy())
            {
                subcarrierSpacingHz =
                    static_cast<double>(txSpecPhy->GetPhy()->GetSubcarrierSpacing());
            }
        }

        // Populate transparent-payload feeder SNR cascade (if configured on RX or TX)
        if (feederSnrLinear <= 0.0)
        {
            double snrF = GetFeederSnrLinear(txMob, rxMob);
            if (snrF <= 0.0 && txSpecPhy)
            {
                snrF = txSpecPhy->GetFeederSnrLinear(txMob, rxMob);
            }
            feederSnrLinear = snrF;
        }
    };

    if (nrDataRxParams)
    {
        populateNtnSignalParams(nrDataRxParams->txPhy,
                                nrDataRxParams->residualCfoHz,
                                nrDataRxParams->subcarrierSpacingHz,
                                nrDataRxParams->feederSnrLinear);
    }
    else if (dlCtrlRxParams)
    {
        populateNtnSignalParams(dlCtrlRxParams->txPhy,
                                dlCtrlRxParams->residualCfoHz,
                                dlCtrlRxParams->subcarrierSpacingHz,
                                dlCtrlRxParams->feederSnrLinear);
    }
    else if (ulCtrlRxParams)
    {
        populateNtnSignalParams(ulCtrlRxParams->txPhy,
                                ulCtrlRxParams->residualCfoHz,
                                ulCtrlRxParams->subcarrierSpacingHz,
                                ulCtrlRxParams->feederSnrLinear);
    }
    else if (csiRsRxParams)
    {
        populateNtnSignalParams(csiRsRxParams->txPhy,
                                csiRsRxParams->residualCfoHz,
                                csiRsRxParams->subcarrierSpacingHz,
                                csiRsRxParams->feederSnrLinear);
    }

    // If an approaching satellite (single-hop or two-hop bent-pipe) contracts propagation delay
    // so that a consecutive burst arrives before the uncompressed end of the previous burst,
    // complete and clean up the previous burst before adding this signal to interference tracking.
    MaybeCompleteContractedRx(nrDataRxParams, dlCtrlRxParams, ulCtrlRxParams, duration);

    // MaybeCompleteContractedRx() may synchronously deliver MIB/SIB1 or RRC reconfiguration
    // (3GPP TS 38.331 Sec. 5.2.2.4, TR 38.821 Sec. 6.2.1), invoking SetNoisePowerSpectralDensity()
    // which replaces m_rxSpectrumModel and recreates all interference calculators on the new
    // bandwidth or numerology. Discard this signal if its pre-converted PSD is now stale.
    if (!m_rxSpectrumModel || params->psd->GetSpectrumModel() != m_rxSpectrumModel)
    {
        NS_LOG_INFO("Dropping signal converted for stale SpectrumModel after contracted RX "
                    "reconfiguration.");
        return;
    }

    // pass it to interference calculations regardless of the type (nr or non-nr)
    m_interferenceData->AddSignalMimo(params, duration);

    // pass the signal to the interference calculator regardless of the type (nr or non-nr)
    if (m_interferenceSrs)
    {
        m_interferenceSrs->AddSignalMimo(params, duration);
    }

    if (nrDataRxParams)
    {
        if (m_interferenceCsiIm && m_interferenceCsiIm->IsChunkProcessorSet() &&
            nrDataRxParams->cellId != m_phy->GetCellId())
        {
            m_interferenceCsiIm->AddSignalMimo(params, duration);
        }

        if (nrDataRxParams->cellId == GetCellId())
        {
            // Receive only signals intended for this receiver. Receive only
            //  - if the receiver is a UE and the signal's RNTI matches the UE's RNTI,
            //  - or if the receiver device is either a gNB or not configured (has no RNTI)
            auto isIntendedRx = (nrDataRxParams->rnti == m_rnti) || !m_hasRnti;

            if (isIntendedRx)
            {
                StartRxData(nrDataRxParams);
            }
            if (!m_isGnb and m_enableDlDataPathlossTrace)
            {
                Ptr<const SpectrumValue> txPsd =
                    DynamicCast<NrSpectrumPhy>(nrDataRxParams->txPhy)->GetTxPowerSpectralDensity();
                Ptr<const SpectrumValue> rxPsd = nrDataRxParams->psd;
                // this value will be used in EndRxData when ProcessReceivedPacketBurst is called
                m_dlDataPathloss = 10 * log10(Integral(*txPsd)) - 10 * log10(Integral(*rxPsd));
            }
        }
        else
        {
            NS_LOG_INFO(" Received DATA not in sync with this signal (cellId="
                        << nrDataRxParams->cellId << ", m_cellId=" << GetCellId() << ")");
        }
    }
    else if (dlCtrlRxParams != nullptr)
    {
        m_interferenceCtrl->AddSignalMimo(params, duration);

        if (!m_isGnb)
        {
            bool hdFddConflict = false;
            if (auto uePhy = DynamicCast<NrUePhy>(m_phy); uePhy && uePhy->IsHalfDuplexFdd())
            {
                const Time rxStart = Simulator::Now();
                const Time rxEnd = rxStart + duration;
                if (uePhy->HasHdFddUlTxConflict(rxStart, rxEnd))
                {
                    NS_LOG_DEBUG("HD-FDD UE RF switch in UL TX/guard; ignoring overlapping DL "
                                 "CTRL/PSS signal from cellId="
                                 << dlCtrlRxParams->cellId);
                    hdFddConflict = true;
                }
            }

            if (!hdFddConflict)
            {
                if (dlCtrlRxParams->pss)
                {
                    if (dlCtrlRxParams->cellId == GetCellId())
                    {
                        NS_LOG_DEBUG(
                            "Receiving PSS from Serving Cell with Id: " << dlCtrlRxParams->cellId);
                    }
                    else
                    {
                        NS_LOG_DEBUG(
                            "Receiving PSS from Neighbor Cell with Id: " << dlCtrlRxParams->cellId);
                    }

                    if (!m_phyRxPssCallback.IsNull())
                    {
                        m_phyRxPssCallback(dlCtrlRxParams->cellId, dlCtrlRxParams->psd);
                    }
                }

                if (dlCtrlRxParams->cellId == GetCellId())
                {
                    m_interferenceCtrl->StartRxMimo(params);
                    StartRxDlCtrl(dlCtrlRxParams);

                    if (m_enableDlCtrlPathlossTrace)
                    {
                        Ptr<const SpectrumValue> txPsd =
                            DynamicCast<NrSpectrumPhy>(dlCtrlRxParams->txPhy)
                                ->GetTxPowerSpectralDensity();
                        Ptr<const SpectrumValue> rxPsd = dlCtrlRxParams->psd;
                        double pathloss =
                            10 * log10(Integral(*txPsd)) - 10 * log10(Integral(*rxPsd));
                        m_dlCtrlPathlossTrace(GetCellId(),
                                              GetBwpId(),
                                              GetMobility()->GetObject<Node>()->GetId(),
                                              pathloss);
                    }
                }
                else
                {
                    NS_LOG_INFO("Received DL CTRL, but not in sync with this signal (cellId="
                                << dlCtrlRxParams->cellId << ", m_cellId=" << GetCellId() << ")");
                }
            }
        }
        else
        {
            NS_LOG_DEBUG("DL CTRL ignored at gNB");
        }
    }
    else if (ulCtrlRxParams != nullptr)
    {
        if (m_isGnb) // only gNBs should enter into reception of UL CTRL signals
        {
            if (ulCtrlRxParams->cellId == GetCellId())
            {
                if (IsOnlySrs(ulCtrlRxParams->ctrlMsgList))
                {
                    StartRxSrs(ulCtrlRxParams);
                }
                else
                {
                    StartRxUlCtrl(ulCtrlRxParams);
                }
            }
            else
            {
                NS_LOG_INFO("Received UL CTRL, but not in sync with this signal (cellId="
                            << ulCtrlRxParams->cellId << ", m_cellId=" << GetCellId() << ")");
            }
        }
        else
        {
            NS_LOG_DEBUG("UL CTRL ignored at UE device");
        }
    }
    else if (csiRsRxParams != nullptr)
    {
        if (m_hasRnti && csiRsRxParams->cellId == GetCellId())
        {
            StartRxCsiRs(csiRsRxParams);
        }
    }
    else
    {
        NS_LOG_INFO("Received non-nr signal of duration:" << duration);
    }

    // If in RX or TX state, do not change to CCA_BUSY until is finished
    // RX or TX state. If in IDLE state, then ok, move to CCA_BUSY if the
    // channel is found busy.
    if (m_unlicensedMode && m_state == IDLE)
    {
        MaybeCcaBusy();
    }
}

void
NrSpectrumPhy::StartTxDataFrames(const Ptr<PacketBurst>& pb,
                                 const std::list<Ptr<NrControlMessage>>& ctrlMsgList,
                                 const std::shared_ptr<DciInfoElementTdma> dci,
                                 const Time& duration)
{
    NS_LOG_FUNCTION(this);
    switch (m_state)
    {
    case RX_DATA:
        /* no break */
        [[fallthrough]];
    case RX_DL_CTRL:
        /* no break */
        [[fallthrough]];
    case RX_UL_CTRL:
        /* no break*/
        [[fallthrough]];
    case RX_UL_SRS:
        NS_FATAL_ERROR("Cannot TX while RX.");
        break;
    case TX:
        // No break, gNB may transmit multiple times to multiple UEs
        [[fallthrough]];
    case CCA_BUSY:
        NS_LOG_WARN("Start transmitting DATA while in CCA_BUSY state.");
        /* no break */
        [[fallthrough]];
    case IDLE: {
        NS_ASSERT(m_txPsd);

        ChangeState(TX, duration);

        Ptr<NrSpectrumSignalParametersDataFrame> txParams =
            Create<NrSpectrumSignalParametersDataFrame>();
        txParams->duration = duration;
        txParams->txPhy = this->GetObject<SpectrumPhy>();
        txParams->psd = m_txPsd;
        txParams->packetBurst = pb;
        txParams->cellId = GetCellId();
        txParams->ctrlMsgList = ctrlMsgList;
        txParams->rnti = dci->m_rnti;
        txParams->precodingMatrix = dci->m_precMats;
        txParams->txTime = Simulator::Now();
        txParams->feederSwitchoverEpoch = m_feederSwitchoverEpoch;
        if (m_phy)
        {
            txParams->subcarrierSpacingHz = static_cast<double>(m_phy->GetSubcarrierSpacing());
        }

        /* This section is used for trace */
        if (m_isGnb)
        {
            GnbPhyPacketCountParameter traceParam;
            traceParam.m_noBytes = (txParams->packetBurst) ? txParams->packetBurst->GetSize() : 0;
            traceParam.m_cellId = txParams->cellId;
            traceParam.m_isTx = true;
            traceParam.m_subframeno = 0; // TODO extend this

            m_txPacketTraceGnb(traceParam);
        }

        m_txDataTrace(duration);

        if (m_channel)
        {
            m_channel->StartTx(txParams);
        }
        else
        {
            NS_LOG_WARN("Working without channel (i.e., under test)");
        }

        TrackEndTxEvent(Simulator::Schedule(duration, &NrSpectrumPhy::EndTx, this));
        m_activeTransmissions++;
    }
    break;
    default:
        NS_LOG_FUNCTION(this << "Programming Error. Code should not reach this point");
    }
}

bool
NrSpectrumPhy::IsTransmitting()
{
    return m_state == TX;
}

void
NrSpectrumPhy::StartTxDlControlFrames(const std::list<Ptr<NrControlMessage>>& ctrlMsgList,
                                      const Time& duration)
{
    NS_LOG_FUNCTION(this << duration.As(Time::S));
    NS_LOG_LOGIC(this << " state: " << m_state);

    switch (m_state)
    {
    case RX_DATA:
        /* no break */
    case RX_DL_CTRL:
        /* no break */
    case RX_UL_CTRL:
        /* no break*/
    case RX_UL_SRS:
        NS_FATAL_ERROR("Cannot TX while RX.");
        break;
    case TX:
        NS_FATAL_ERROR("Cannot TX while already TX.");
        break;
    case CCA_BUSY:
        NS_LOG_WARN("Start transmitting DL CTRL while in CCA_BUSY state.");
        /* no break */
    case IDLE: {
        NS_ASSERT(m_txPsd);
        ChangeState(TX, duration);
        Ptr<NrSpectrumSignalParametersDlCtrlFrame> txParams =
            Create<NrSpectrumSignalParametersDlCtrlFrame>();
        txParams->duration = duration;
        txParams->txPhy = GetObject<SpectrumPhy>();
        txParams->psd = m_txPsd;
        txParams->cellId = GetCellId();
        txParams->pss = true;
        txParams->ctrlMsgList = ctrlMsgList;
        txParams->txTime = Simulator::Now();
        txParams->feederSwitchoverEpoch = m_feederSwitchoverEpoch;
        if (m_phy)
        {
            txParams->subcarrierSpacingHz = static_cast<double>(m_phy->GetSubcarrierSpacing());
        }

        m_txCtrlTrace(duration);
        if (m_channel)
        {
            m_channel->StartTx(txParams);
        }
        else
        {
            NS_LOG_WARN("Working without channel (i.e., under test)");
        }

        TrackEndTxEvent(Simulator::Schedule(duration, &NrSpectrumPhy::EndTx, this));
        m_activeTransmissions++;
    }
    }
}

void
NrSpectrumPhy::StartTxCsiRs(uint16_t rnti, uint16_t beamId)
{
    NS_LOG_LOGIC(this << " state: " << m_state);
    // we simulate 1ns signals for CSi-RS during DL CTRL duration,
    // the real overhead is correctly calculated in the TB size
    Time duration = NanoSeconds(1);

    switch (m_state)
    {
    case RX_DATA:
        /* no break */
    case RX_DL_CTRL:
        /* no break */
    case RX_UL_CTRL:
        /* no break*/
    case RX_UL_SRS:
        NS_FATAL_ERROR("Cannot TX while RX.");
        break;
    case TX:
        NS_FATAL_ERROR("Cannot TX while already TX.");
        break;
    case CCA_BUSY:
        NS_LOG_WARN("Start transmitting CSI-RS while in CCA_BUSY state.");
        /* no break */
    case IDLE: {
        NS_ASSERT(m_txPsd);
        Ptr<NrSpectrumSignalParametersCsiRs> csiRs = Create<NrSpectrumSignalParametersCsiRs>();
        csiRs->duration = duration;
        csiRs->txPhy = GetObject<SpectrumPhy>();
        csiRs->psd = m_txPsd;
        csiRs->cellId = GetCellId();
        csiRs->rnti = rnti;
        csiRs->beamId = beamId;
        csiRs->txTime = Simulator::Now();
        csiRs->feederSwitchoverEpoch = m_feederSwitchoverEpoch;
        if (m_phy)
        {
            csiRs->subcarrierSpacingHz = static_cast<double>(m_phy->GetSubcarrierSpacing());
        }

        if (m_channel)
        {
            NS_LOG_DEBUG("gNB with cellId " << GetCellId()
                                            << " transmitting CSI-RS for RNTI:" << csiRs->rnti);
            m_channel->StartTx(csiRs);
        }
        else
        {
            NS_LOG_WARN("Working without channel (i.e., under test)");
        }
    }
    }
}

void
NrSpectrumPhy::StartTxUlControlFrames(const std::list<Ptr<NrControlMessage>>& ctrlMsgList,
                                      const Time& duration)
{
    NS_LOG_FUNCTION(this << duration.As(Time::S));
    NS_LOG_LOGIC(this << " state: " << m_state);

    switch (m_state)
    {
    case RX_DATA:
        /* no break */
    case RX_DL_CTRL:
        /* no break */
    case RX_UL_CTRL:
        /* no break */
    case RX_UL_SRS:
        NS_FATAL_ERROR("Cannot TX while RX.");
        break;
    case TX:
        NS_FATAL_ERROR("Cannot TX while already TX.");
        break;
    case CCA_BUSY:
        NS_LOG_WARN("Start transmitting UL CTRL while in CCA_BUSY state");
        /* no break */
    case IDLE: {
        NS_ASSERT(m_txPsd);
        ChangeState(TX, duration);
        Ptr<NrSpectrumSignalParametersUlCtrlFrame> txParams =
            Create<NrSpectrumSignalParametersUlCtrlFrame>();
        txParams->duration = duration;
        txParams->txPhy = GetObject<SpectrumPhy>();
        txParams->psd = m_txPsd;
        txParams->cellId = GetCellId();
        txParams->ctrlMsgList = ctrlMsgList;
        txParams->txTime = Simulator::Now();
        txParams->feederSwitchoverEpoch = m_feederSwitchoverEpoch;
        if (m_phy)
        {
            txParams->subcarrierSpacingHz = static_cast<double>(m_phy->GetSubcarrierSpacing());
        }

        m_txCtrlTrace(duration);
        if (m_channel)
        {
            m_channel->StartTx(txParams);
        }
        else
        {
            NS_LOG_WARN("Working without channel (i.e., under test)");
        }
        TrackEndTxEvent(Simulator::Schedule(duration, &NrSpectrumPhy::EndTx, this));
        m_activeTransmissions++;
    }
    }
}

void
NrSpectrumPhy::AddDataPowerChunkProcessor(const Ptr<NrChunkProcessor>& p)
{
    NS_LOG_FUNCTION(this << p);
    m_interferenceData->AddRsPowerChunkProcessor(p);
}

void
NrSpectrumPhy::AddDataSinrChunkProcessor(const Ptr<NrChunkProcessor>& p)
{
    NS_LOG_FUNCTION(this);
    m_interferenceData->AddSinrChunkProcessor(p);
}

void
NrSpectrumPhy::AddSrsSinrChunkProcessor(const Ptr<NrChunkProcessor>& p)
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT_MSG(m_isGnb && m_interferenceSrs,
                  "SRS interference object does not exist or this device is not gNb so the "
                  "function should not be called.");
    m_interferenceSrs->AddSinrChunkProcessor(p);
}

void
NrSpectrumPhy::ReportDlCtrlSinr(const SpectrumValue& sinr)
{
    NS_LOG_FUNCTION(this);
    Ptr<NrUePhy> phy = (DynamicCast<NrUePhy>(m_phy));
    NS_ABORT_MSG_UNLESS(
        phy,
        "This function should only be called for NrSpectrumPhy belonging to NrUEPhy");
    phy->ReportDlCtrlSinr(sinr);
}

void
NrSpectrumPhy::UpdateSrsSinrPerceived(const SpectrumValue& srsSinr)
{
    NS_LOG_FUNCTION(this << srsSinr);
    NS_LOG_INFO("Update SRS SINR perceived with this value: " << srsSinr);

    for (auto& srsCallback : m_srsSinrReportCallback)
    {
        srsCallback(GetCellId(),
                    m_currentSrsRnti,
                    Sum(srsSinr) / (srsSinr.GetSpectrumModel()->GetNumBands()));
    }
}

void
NrSpectrumPhy::UpdateSrsSnrPerceived(const double srsSnr)
{
    NS_LOG_FUNCTION(this << srsSnr);
    NS_LOG_INFO("Update SRS SNR perceived with this value: " << srsSnr);

    for (auto& srsSnrCallback : m_srsSnrReportCallback)
    {
        srsSnrCallback(GetCellId(), m_currentSrsRnti, srsSnr);
    }
}

void
NrSpectrumPhy::AddRsPowerChunkProcessor(const Ptr<NrChunkProcessor>& p)
{
    NS_LOG_FUNCTION(this);
    m_interferenceCtrl->AddRsPowerChunkProcessor(p);
}

void
NrSpectrumPhy::AddDlCtrlSinrChunkProcessor(const Ptr<NrChunkProcessor>& p)
{
    NS_LOG_FUNCTION(this);
    m_interferenceCtrl->AddSinrChunkProcessor(p);
}

void
NrSpectrumPhy::UpdateSinrPerceived(const SpectrumValue& sinr)
{
    NS_LOG_FUNCTION(this << sinr);
    NS_LOG_INFO("Update SINR perceived with this value: " << sinr);
    m_sinrPerceived = sinr;
}

void
NrSpectrumPhy::InstallPhy(const Ptr<NrPhy>& phyModel)
{
    m_phy = phyModel;
}

Ptr<NrPhy>
NrSpectrumPhy::GetPhy() const
{
    return m_phy;
}

void
NrSpectrumPhy::SetAntenna(const Ptr<Object> antenna)
{
    m_antennaPanels.resize(1);
    m_antennaPanels[0] = antenna;
}

void
NrSpectrumPhy::AddPanel(const Ptr<Object> antenna)
{
    m_antennaPanels.emplace_back(antenna);
}

void
NrSpectrumPhy::SetActivePanel(const uint8_t panelIndex)
{
    m_activePanelIndex = panelIndex;
}

Ptr<SpectrumChannel>
NrSpectrumPhy::GetSpectrumChannel() const
{
    return m_channel;
}

Ptr<NrInterference>
NrSpectrumPhy::GetNrInterference() const
{
    NS_LOG_FUNCTION(this);
    return m_interferenceData;
}

void
NrSpectrumPhy::ResetHarqProcess(bool isDownlink,
                                uint16_t rnti,
                                uint8_t harqProcessId,
                                bool hasNdiToggle,
                                uint8_t ndiToggle)
{
    m_harqPhyModule.ResetHarqProcessForNewTx(isDownlink,
                                             rnti,
                                             harqProcessId,
                                             hasNdiToggle,
                                             ndiToggle);
}

void
NrSpectrumPhy::NotifyDlDciNdi(uint16_t rnti,
                              uint8_t harqProcessId,
                              bool hasNdiToggle,
                              uint8_t ndiToggle,
                              uint8_t legacyNdi)
{
    NS_LOG_FUNCTION(this << rnti << +harqProcessId << hasNdiToggle << +ndiToggle << +legacyNdi);

    if (!m_harqPhyModule.IsNewTransmission(true,
                                           rnti,
                                           harqProcessId,
                                           hasNdiToggle,
                                           ndiToggle,
                                           legacyNdi))
    {
        return;
    }

    auto activeTbIt = m_transportBlocks.find(rnti);
    const bool sameHarqProcInFlight =
        (m_state == RX_DATA) && (activeTbIt != m_transportBlocks.end()) &&
        activeTbIt->second.m_expected.m_isDownlink &&
        (activeTbIt->second.m_expected.m_harqProcessId == harqProcessId);
    const auto resetKey = std::make_tuple(true, rnti, harqProcessId);
    if (sameHarqProcInFlight)
    {
        m_deferredNdiHarqResets[resetKey] = DeferredNdiHarqReset{hasNdiToggle, ndiToggle};
    }
    else
    {
        ResetHarqProcess(true, rnti, harqProcessId, hasNdiToggle, ndiToggle);
        m_deferredNdiHarqResets.erase(resetKey);
    }
}

void
NrSpectrumPhy::AbortActiveRx()
{
    NS_LOG_FUNCTION(this);
    const bool wasRxData = (m_state == RX_DATA);

    if (m_endRxDataEvent.IsPending())
    {
        Simulator::Cancel(m_endRxDataEvent);
    }
    m_endRxDataEvent = EventId();

    if (m_endRxCtrlEvent.IsPending())
    {
        Simulator::Cancel(m_endRxCtrlEvent);
    }
    m_endRxCtrlEvent = EventId();

    if (m_endRxSrsEvent.IsPending())
    {
        Simulator::Cancel(m_endRxSrsEvent);
    }
    m_endRxSrsEvent = EventId();

    if (m_endRxCsiRsEvent.IsPending())
    {
        Simulator::Cancel(m_endRxCsiRsEvent);
    }
    m_endRxCsiRsEvent = EventId();

    if (m_checkCsiImEvent.IsPending())
    {
        Simulator::Cancel(m_checkCsiImEvent);
    }
    m_checkCsiImEvent = EventId();

    if (m_endRxCsiImEvent.IsPending())
    {
        Simulator::Cancel(m_endRxCsiImEvent);
    }
    m_endRxCsiImEvent = EventId();

    for (auto& ev : m_deferredRxEvents)
    {
        if (ev.IsPending())
        {
            Simulator::Cancel(ev);
        }
    }
    m_deferredRxEvents.clear();

    if (m_interferenceData)
    {
        m_interferenceData->AbortRx();
    }
    if (m_interferenceCtrl)
    {
        m_interferenceCtrl->AbortRx();
    }
    if (m_interferenceSrs)
    {
        m_interferenceSrs->AbortRx();
    }
    if (m_interferenceCsiRs)
    {
        m_interferenceCsiRs->AbortRx();
        if (m_activeCsiRsSignal)
        {
            m_interferenceCsiRs->EndSignalMimoEarly(m_activeCsiRsSignal);
        }
    }
    m_activeCsiRsSignal = nullptr;
    if (m_interferenceCsiIm)
    {
        m_interferenceCsiIm->AbortRx();
        if (m_activeCsiImSignal)
        {
            m_interferenceCsiIm->EndSignalMimoEarly(m_activeCsiImSignal);
        }
    }
    m_activeCsiImSignal = nullptr;

    m_rxPacketBurstList.clear();
    m_rxControlMessageList.clear();
    m_activeRxDataSignals.clear();
    m_activeRxCtrlSignals.clear();
    m_activeRxSrsSignals.clear();
    m_activeRxTransportBlocks.clear();
    m_activeRxTbArmTimes.clear();
    m_mimoSinrPerceived.clear();
    m_firstRxStart = Seconds(0);
    m_firstRxDuration = Seconds(0);
    m_firstRxNominalDuration = Seconds(0);
    m_firstRxCellId = 0;
    m_ctrlEndTime = Seconds(0);

    if (wasRxData)
    {
        if (!m_isGnb)
        {
            m_transportBlocks.clear();
            m_pendingTbArmTimes.clear();
        }
        if (!m_deferredNdiHarqResets.empty())
        {
            auto deferredResets = std::move(m_deferredNdiHarqResets);
            m_deferredNdiHarqResets.clear();
            for (const auto& [key, deferredReset] : deferredResets)
            {
                const auto& [isDl, resetRnti, resetPid] = key;
                ResetHarqProcess(isDl,
                                 resetRnti,
                                 resetPid,
                                 deferredReset.hasNdiToggle,
                                 deferredReset.ndiToggle);
            }
        }
    }

    if (m_state == RX_DATA || m_state == RX_DL_CTRL || m_state == RX_UL_CTRL ||
        m_state == RX_UL_SRS)
    {
        if (m_checkIfIsIdleEvent.IsPending())
        {
            m_checkIfIsIdleEvent.Cancel();
        }
        m_busyTimeEnds = Seconds(0);
        ChangeState(IDLE, Seconds(0));
    }
}

void
NrSpectrumPhy::AbortActiveTx()
{
    NS_LOG_FUNCTION(this);
    for (auto& ev : m_endTxEvents)
    {
        if (ev.IsPending())
        {
            Simulator::Cancel(ev);
        }
    }
    m_endTxEvents.clear();
    m_activeTransmissions = 0;

    if (m_state == TX)
    {
        if (m_checkIfIsIdleEvent.IsPending())
        {
            m_checkIfIsIdleEvent.Cancel();
        }
        m_busyTimeEnds = Seconds(0);
        ChangeState(IDLE, Seconds(0));
    }
}

void
NrSpectrumPhy::AbortActiveRxTx()
{
    NS_LOG_FUNCTION(this);
    AbortActiveRx();
    AbortActiveTx();
}

void
NrSpectrumPhy::ResetHarq()
{
    NS_LOG_FUNCTION(this);
    m_harqPhyModule.ClearAllHarqBuffers();
    m_deferredNdiHarqResets.clear();
    m_transportBlocks.clear();
    m_pendingTbArmTimes.clear();
    m_activeRxTransportBlocks.clear();
    m_activeRxTbArmTimes.clear();
    AbortActiveRxTx();
}

void
NrSpectrumPhy::ResetHarqForRnti(uint16_t rnti)
{
    NS_LOG_FUNCTION(this << rnti);
    m_harqPhyModule.ClearHarqBuffersForRnti(rnti);
    m_transportBlocks.erase(rnti);
    m_pendingTbArmTimes.erase(rnti);
    m_activeRxTransportBlocks.erase(rnti);
    m_activeRxTbArmTimes.erase(rnti);
    for (auto it = m_deferredNdiHarqResets.begin(); it != m_deferredNdiHarqResets.end();)
    {
        if (std::get<1>(it->first) == rnti)
        {
            it = m_deferredNdiHarqResets.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

void
NrSpectrumPhy::AddExpectedTb(ExpectedTb expectedTb)
{
    AddExpectedTbInternal(std::move(expectedTb), Time::Min(), Time(0), false);
}

void
NrSpectrumPhy::AddExpectedTbWithTimingRef(ExpectedTb expectedTb,
                                          Time expectedDlRefTime,
                                          Time appliedTaOffset)
{
    AddExpectedTbInternal(std::move(expectedTb), expectedDlRefTime, appliedTaOffset, true);
}

void
NrSpectrumPhy::AddExpectedTbInternal(ExpectedTb expectedTb,
                                     Time expectedDlRefTime,
                                     Time appliedTaOffset,
                                     bool hasAppliedTaOffset)
{
    NS_LOG_FUNCTION(this);

    const Time now = Simulator::Now();
    const Time dlRefTime = (expectedDlRefTime != Time::Min()) ? expectedDlRefTime : now;
    const TbTimingRef timingRef{now, dlRefTime, appliedTaOffset, hasAppliedTaOffset};

    if (!IsGnb())
    {
        NS_ASSERT_MSG(m_hasRnti, "Cannot send TB to a UE whose RNTI has not been set");
        NS_ASSERT_MSG(m_rnti == expectedTb.m_rnti,
                      "RNTI of the receiving UE must match the RNTI of the TB");

        // Per 3GPP TS 38.321 clauses 5.3.2.2 and 5.4.2.2, arming a new transmission (toggled
        // 1-bit NDI or legacy NDI == 1) resets both the soft-combining buffer and the decoded-TB
        // flag so a subsequent retransmission neither combines with stale history nor gets falsely
        // suppressed by a prior TB.
        if (m_harqPhyModule.IsNewTransmission(expectedTb.m_isDownlink,
                                              expectedTb.m_rnti,
                                              expectedTb.m_harqProcessId,
                                              expectedTb.m_hasNdiToggle,
                                              expectedTb.m_ndiToggle,
                                              expectedTb.m_ndi))
        {
            ResetHarqProcess(expectedTb.m_isDownlink,
                             expectedTb.m_rnti,
                             expectedTb.m_harqProcessId,
                             expectedTb.m_hasNdiToggle,
                             expectedTb.m_ndiToggle);
            m_deferredNdiHarqResets.erase(std::make_tuple(expectedTb.m_isDownlink,
                                                          expectedTb.m_rnti,
                                                          expectedTb.m_harqProcessId));
        }

        auto it = m_transportBlocks.find(expectedTb.m_rnti);
        if (it != m_transportBlocks.end())
        {
            // might be a TB of an unreceived packet (due to high propagation losses)
            m_transportBlocks.erase(it);
        }

        m_transportBlocks.emplace(expectedTb.m_rnti, expectedTb);
        m_pendingTbArmTimes[expectedTb.m_rnti] = TbTimingRef{now, now, Time(0), false};
        NS_LOG_INFO("Add expected TB for rnti "
                    << expectedTb.m_rnti << " size=" << expectedTb.m_tbSize
                    << " mcs=" << static_cast<uint32_t>(expectedTb.m_mcs)
                    << " symstart=" << static_cast<uint32_t>(expectedTb.m_symStart)
                    << " numSym=" << static_cast<uint32_t>(expectedTb.m_numSym));
        return;
    }

    // On gNB UL, check whether an accepted RF burst for this RNTI is already in RX_DATA (e.g.,
    // early arrival under negative residual TA). Bind directly into m_activeRxTransportBlocks
    // only when no valid active TB is already bound for this RNTI; never replace a valid
    // in-flight active TB with heuristic span/midpoint checks.
    if (m_state == RX_DATA && !expectedTb.m_isDownlink)
    {
        for (const auto& activeSig : m_activeRxDataSignals)
        {
            auto activeData =
                DynamicCast<const NrSpectrumSignalParametersDataFrame>(activeSig.params);
            if (!activeData || activeData->rnti != expectedTb.m_rnti)
            {
                continue;
            }

            const bool newAgeOk =
                IsUlExpectedTbTimingCompatible(activeData, activeSig.origSignalStart, timingRef);
            const bool newDurOk = IsExpectedTbDurationCompatible(expectedTb, activeData->duration);
            auto activeTbIt = m_activeRxTransportBlocks.find(expectedTb.m_rnti);

            bool shouldBindToActive = false;
            if (activeTbIt == m_activeRxTransportBlocks.end())
            {
                shouldBindToActive = newAgeOk && newDurOk;
            }
            else if (newAgeOk && newDurOk)
            {
                auto activeArmIt = m_activeRxTbArmTimes.find(expectedTb.m_rnti);
                const bool existingAgeOk =
                    (activeArmIt == m_activeRxTbArmTimes.end()) ||
                    IsUlExpectedTbTimingCompatible(activeData,
                                                   activeSig.origSignalStart,
                                                   activeArmIt->second);
                const bool existingDurOk =
                    IsExpectedTbDurationCompatible(activeTbIt->second.m_expected,
                                                   activeData->duration);
                shouldBindToActive = (!existingAgeOk || !existingDurOk);
            }

            if (shouldBindToActive)
            {
                if (m_harqPhyModule.IsNewTransmission(expectedTb.m_isDownlink,
                                                      expectedTb.m_rnti,
                                                      expectedTb.m_harqProcessId,
                                                      expectedTb.m_hasNdiToggle,
                                                      expectedTb.m_ndiToggle,
                                                      expectedTb.m_ndi))
                {
                    ResetHarqProcess(expectedTb.m_isDownlink,
                                     expectedTb.m_rnti,
                                     expectedTb.m_harqProcessId,
                                     expectedTb.m_hasNdiToggle,
                                     expectedTb.m_ndiToggle);
                    m_deferredNdiHarqResets.erase(std::make_tuple(expectedTb.m_isDownlink,
                                                                  expectedTb.m_rnti,
                                                                  expectedTb.m_harqProcessId));
                }
                m_activeRxTransportBlocks.erase(expectedTb.m_rnti);
                m_activeRxTransportBlocks.emplace(expectedTb.m_rnti, expectedTb);
                m_activeRxTbArmTimes[expectedTb.m_rnti] = timingRef;
                m_transportBlocks.erase(expectedTb.m_rnti);
                m_pendingTbArmTimes.erase(expectedTb.m_rnti);
                NS_LOG_INFO("Late-bound expected UL TB for rnti "
                            << expectedTb.m_rnti << " size=" << expectedTb.m_tbSize
                            << " mcs=" << static_cast<uint32_t>(expectedTb.m_mcs)
                            << " symstart=" << static_cast<uint32_t>(expectedTb.m_symStart)
                            << " numSym=" << static_cast<uint32_t>(expectedTb.m_numSym));
                return;
            }
            break;
        }
    }

    // Per 3GPP TS 38.321 clause 5.4.2.2, arming a new transmission (toggled 1-bit NDI or legacy
    // NDI == 1) resets the HARQ process soft buffer and decoded flag. If an earlier burst on the
    // exact same (rnti, pid) is still in-flight in m_activeRxTransportBlocks, defer the reset
    // until that in-flight burst finishes so its soft combining / decode is not clobbered, while
    // guaranteeing the reset still executes even if the newly armed burst never arrives.
    if (m_harqPhyModule.IsNewTransmission(expectedTb.m_isDownlink,
                                          expectedTb.m_rnti,
                                          expectedTb.m_harqProcessId,
                                          expectedTb.m_hasNdiToggle,
                                          expectedTb.m_ndiToggle,
                                          expectedTb.m_ndi))
    {
        auto activeTbIt = m_activeRxTransportBlocks.find(expectedTb.m_rnti);
        const bool sameHarqProcInFlight =
            (activeTbIt != m_activeRxTransportBlocks.end()) &&
            (activeTbIt->second.m_expected.m_isDownlink == expectedTb.m_isDownlink) &&
            (activeTbIt->second.m_expected.m_harqProcessId == expectedTb.m_harqProcessId);
        const auto resetKey = std::make_tuple(expectedTb.m_isDownlink,
                                              expectedTb.m_rnti,
                                              expectedTb.m_harqProcessId);
        if (sameHarqProcInFlight)
        {
            m_deferredNdiHarqResets[resetKey] =
                DeferredNdiHarqReset{expectedTb.m_hasNdiToggle, expectedTb.m_ndiToggle};
        }
        else
        {
            ResetHarqProcess(expectedTb.m_isDownlink,
                             expectedTb.m_rnti,
                             expectedTb.m_harqProcessId,
                             expectedTb.m_hasNdiToggle,
                             expectedTb.m_ndiToggle);
            m_deferredNdiHarqResets.erase(resetKey);
        }
    }

    auto it = m_transportBlocks.find(expectedTb.m_rnti);
    if (it != m_transportBlocks.end())
    {
        // might be a TB of an unreceived packet (due to high propagation losses)
        m_transportBlocks.erase(it);
    }

    m_transportBlocks.emplace(expectedTb.m_rnti, expectedTb);
    m_pendingTbArmTimes[expectedTb.m_rnti] = timingRef;
    NS_LOG_INFO("Add expected TB for rnti "
                << expectedTb.m_rnti << " size=" << expectedTb.m_tbSize
                << " mcs=" << static_cast<uint32_t>(expectedTb.m_mcs)
                << " symstart=" << static_cast<uint32_t>(expectedTb.m_symStart)
                << " numSym=" << static_cast<uint32_t>(expectedTb.m_numSym));
}

bool
NrSpectrumPhy::HasExpectedDlTb(uint16_t rnti) const
{
    if (m_state != RX_DATA)
    {
        return false;
    }
    auto it = m_transportBlocks.find(rnti);
    return it != m_transportBlocks.end() && it->second.m_expected.m_isDownlink;
}

bool
NrSpectrumPhy::IsEvaluatingEndRxData() const
{
    return m_isEvaluatingEndRxData;
}

std::vector<NrSpectrumPhy::ActiveUlRxTimingGroup>
NrSpectrumPhy::GetActiveUlRxTimingGroups() const
{
    struct TimingKey
    {
        SfnSf sfn;
        uint8_t symStart{0};

        bool operator<(const TimingKey& rhs) const
        {
            if (sfn.GetFrame() != rhs.sfn.GetFrame())
            {
                return sfn.GetFrame() < rhs.sfn.GetFrame();
            }
            if (sfn.GetSubframe() != rhs.sfn.GetSubframe())
            {
                return sfn.GetSubframe() < rhs.sfn.GetSubframe();
            }
            if (sfn.GetSlot() != rhs.sfn.GetSlot())
            {
                return sfn.GetSlot() < rhs.sfn.GetSlot();
            }
            return symStart < rhs.symStart;
        }
    };

    std::map<TimingKey, std::map<uint16_t, std::vector<int>>> grouped;
    for (const auto& [rnti, tbInfo] : m_activeRxTransportBlocks)
    {
        if (tbInfo.m_expected.m_isDownlink)
        {
            continue;
        }
        const TimingKey key{tbInfo.m_expected.m_sfn, tbInfo.m_expected.m_symStart};
        grouped[key][rnti] = tbInfo.m_expected.m_rbBitmap;
    }

    std::vector<ActiveUlRxTimingGroup> result;
    result.reserve(grouped.size());
    for (auto& [key, rntiMap] : grouped)
    {
        ActiveUlRxTimingGroup group;
        group.sfn = key.sfn;
        group.symStart = key.symStart;
        std::set<int> rbUnion;
        for (const auto& [rnti, rbBitmap] : rntiMap)
        {
            rbUnion.insert(rbBitmap.begin(), rbBitmap.end());
        }
        group.rntiRbBitmaps = std::move(rntiMap);
        group.rbBitmap.assign(rbUnion.begin(), rbUnion.end());
        result.push_back(std::move(group));
    }
    return result;
}

bool
NrSpectrumPhy::GetActiveUlExpectedTbTiming(uint16_t rnti, SfnSf& sfn, uint8_t& symStart) const
{
    auto it = m_activeRxTransportBlocks.find(rnti);
    if (it == m_activeRxTransportBlocks.end() || it->second.m_expected.m_isDownlink)
    {
        return false;
    }
    sfn = it->second.m_expected.m_sfn;
    symStart = it->second.m_expected.m_symStart;
    return true;
}

bool
NrSpectrumPhy::HasActiveUlExpectedTb(uint16_t rnti) const
{
    auto it = m_activeRxTransportBlocks.find(rnti);
    return it != m_activeRxTransportBlocks.end() && !it->second.m_expected.m_isDownlink;
}

void
NrSpectrumPhy::AddExpectedSrsRnti(uint16_t rnti)
{
    m_currentSrsRnti = rnti;
}

void
NrSpectrumPhy::AddSrsSinrReportCallback(SrsSinrReportCallback callback)
{
    m_srsSinrReportCallback.push_back(callback);
}

void
NrSpectrumPhy::AddSrsSnrReportCallback(SrsSnrReportCallback callback)
{
    m_srsSnrReportCallback.push_back(callback);
}

// private

Time
NrSpectrumPhy::GetNormalCpDuration() const
{
    // 3GPP TS 38.211 Sec. 4.3.2: normal OFDM cyclic prefix duration
    // N_CP,l^mu * Tc = 144 * 64 * 2^(-mu) / (480e3 * 4096) s = 4687.5 / 2^mu ns.
    const uint16_t mu = m_phy ? std::min<uint16_t>(m_phy->GetNumerology(), 6) : 0;
    return Seconds(144.0 / (2048.0 * 15000.0 * static_cast<double>(1U << mu)));
}

Time
NrSpectrumPhy::GetUlTaTolerance() const
{
    return std::max(GetNormalCpDuration(), m_maxTaResidualTolerance);
}

Time
NrSpectrumPhy::GetUlTbBindingTolerance() const
{
    const Time symPeriod = m_phy ? m_phy->GetSymbolPeriod() : Time(0);
    return std::max(GetUlTaTolerance(), symPeriod);
}

Time
NrSpectrumPhy::GetEffectiveUlTaOffset(const TbTimingRef& timingRef) const
{
    if (timingRef.hasAppliedTaOffset)
    {
        return timingRef.appliedTaOffset;
    }
    if (auto gnbPhy = DynamicCast<NrGnbPhy>(m_phy))
    {
        return gnbPhy->GetCellUlTaOffset();
    }
    return Time(0);
}

bool
NrSpectrumPhy::IsUlExpectedTbTimingCompatible(
    const Ptr<const NrSpectrumSignalParametersDataFrame>& params,
    Time origSignalStart,
    const TbTimingRef& timingRef) const
{
    const Time effectiveTaOffset = GetEffectiveUlTaOffset(timingRef);
    const Time expectedUlRxTime = (timingRef.dlRefTime >= effectiveTaOffset)
                                      ? (timingRef.dlRefTime - effectiveTaOffset)
                                      : Time(0);
    const Time bindTol = GetUlTbBindingTolerance();
    const Time arrivalDiff = (origSignalStart >= expectedUlRxTime)
                                 ? (origSignalStart - expectedUlRxTime)
                                 : (expectedUlRxTime - origSignalStart);
    if (arrivalDiff <= bindTol)
    {
        return true;
    }

    // On a non-TA terrestrial link (NrUePhy without NrNtnTimingAdvance) when cell-wide
    // N_TA_offset is zero, the UE transmits at the scheduled gNB symbol boundary (txTime near
    // dlRefTime) and one-way propagation delay shifts arrival strictly forward
    // (origSignalStart >= txTime). Accept the pending TB when txTime aligns with dlRefTime within
    // GetUlTaTolerance() even if cell radius exceeds c * T_sym.
    if (effectiveTaOffset.IsZero() && params && params->txTime != Time::Min() &&
        params->txTime <= origSignalStart)
    {
        auto txSpecPhy = DynamicCast<NrSpectrumPhy>(params->txPhy);
        auto txUePhy = txSpecPhy ? DynamicCast<NrUePhy>(txSpecPhy->GetPhy()) : nullptr;
        const bool isNonTaRealUe = txUePhy && !txUePhy->GetNtnTimingAdvance();
        const bool isNonTaStubWithinSlot =
            !txUePhy && (!m_phy || !m_phy->GetSlotPeriod().IsStrictlyPositive() ||
                         arrivalDiff < m_phy->GetSlotPeriod());
        if (isNonTaRealUe || isNonTaStubWithinSlot)
        {
            const Time txDiff = (params->txTime >= timingRef.dlRefTime)
                                    ? (params->txTime - timingRef.dlRefTime)
                                    : (timingRef.dlRefTime - params->txTime);
            if (txDiff <= GetUlTaTolerance())
            {
                return true;
            }
        }
    }

    return false;
}

bool
NrSpectrumPhy::IsExpectedTbDurationCompatible(const ExpectedTb& expectedTb,
                                              Time nominalDuration) const
{
    if (!m_phy || expectedTb.m_numSym == 0)
    {
        return true;
    }
    const Time symPeriod = m_phy->GetSymbolPeriod();
    if (!symPeriod.IsStrictlyPositive())
    {
        return true;
    }
    const Time expectedDur = symPeriod * expectedTb.m_numSym;
    const Time durationDiff = (expectedDur >= nominalDuration) ? (expectedDur - nominalDuration)
                                                               : (nominalDuration - expectedDur);
    // NrUePhy::UlData() transmits varTtiDuration - 2 ns with NTN slot-boundary truncation bounded
    // by GetNormalCpDuration() (TS 38.211 Sec. 4.3.2), while differing symbol counts differ by
    // >= ~1 OFDM symbol >> normal CP + 2 ns.
    return durationDiff <= (GetNormalCpDuration() + NanoSeconds(2));
}

bool
NrSpectrumPhy::HasActiveRxDataPsdOverlap(const Ptr<const SpectrumValue>& rxPsd) const
{
    if (!rxPsd)
    {
        return false;
    }
    for (const auto& activeSig : m_activeRxDataSignals)
    {
        if (activeSig.params && activeSig.params->psd &&
            activeSig.params->psd->GetSpectrumModel() == rxPsd->GetSpectrumModel() &&
            Sum((*activeSig.params->psd) * (*rxPsd)) != 0.0)
        {
            return true;
        }
    }
    return false;
}

bool
NrSpectrumPhy::HasActiveRxDataRnti(uint16_t rnti) const
{
    for (const auto& activeSig : m_activeRxDataSignals)
    {
        auto activeData = DynamicCast<const NrSpectrumSignalParametersDataFrame>(activeSig.params);
        if (activeData && activeData->rnti == rnti)
        {
            return true;
        }
    }
    return false;
}

void
NrSpectrumPhy::BindPendingTbToActiveRx(const Ptr<const NrSpectrumSignalParametersDataFrame>& params,
                                       Time origSignalStart)
{
    if (!params)
    {
        return;
    }
    const uint16_t rnti = params->rnti;
    const Time nominalDuration = params->duration;
    auto pendIt = m_transportBlocks.find(rnti);
    if (pendIt == m_transportBlocks.end())
    {
        return;
    }
    if (pendIt->second.m_expected.m_isDownlink)
    {
        return;
    }

    auto armIt = m_pendingTbArmTimes.find(rnti);
    const bool hasTimingRef = (armIt != m_pendingTbArmTimes.end());
    const TbTimingRef timingRef =
        hasTimingRef ? armIt->second
                     : TbTimingRef{origSignalStart, origSignalStart, Time(0), true};
    const bool ageOk =
        !hasTimingRef || IsUlExpectedTbTimingCompatible(params, origSignalStart, timingRef);
    const bool durOk = IsExpectedTbDurationCompatible(pendIt->second.m_expected, nominalDuration);

    if (!ageOk || !durOk)
    {
        NS_LOG_INFO("Discarding " << (!ageOk ? "expired" : "duration-incompatible")
                                  << " pending UL ExpectedTb for RNTI " << rnti
                                  << " (origSignalStart=" << origSignalStart.As(Time::US)
                                  << " armTime=" << timingRef.armTime.As(Time::US)
                                  << " dlRefTime=" << timingRef.dlRefTime.As(Time::US)
                                  << " appliedTaOffset=" << timingRef.appliedTaOffset.As(Time::US)
                                  << " bindTol=" << GetUlTbBindingTolerance().As(Time::US)
                                  << " numSym=" << +pendIt->second.m_expected.m_numSym
                                  << " nominalDur=" << nominalDuration.As(Time::US) << ")");
        m_transportBlocks.erase(pendIt);
        if (hasTimingRef)
        {
            m_pendingTbArmTimes.erase(armIt);
        }
        return;
    }

    m_activeRxTransportBlocks.erase(rnti);
    m_activeRxTransportBlocks.emplace(rnti, std::move(pendIt->second));
    m_activeRxTbArmTimes[rnti] = timingRef;
    m_transportBlocks.erase(pendIt);
    if (hasTimingRef)
    {
        m_pendingTbArmTimes.erase(armIt);
    }
}

void
NrSpectrumPhy::MaybeCompleteContractedRx(
    const Ptr<NrSpectrumSignalParametersDataFrame>& nrDataRxParams,
    const Ptr<NrSpectrumSignalParametersDlCtrlFrame>& dlCtrlRxParams,
    const Ptr<NrSpectrumSignalParametersUlCtrlFrame>& ulCtrlRxParams,
    const Time& duration)
{
    if (!m_phy || !m_firstRxDuration.IsStrictlyPositive())
    {
        return;
    }

    const Time now = Simulator::Now();
    const Time rxEnd = m_firstRxStart + m_firstRxDuration;
    if (now <= m_firstRxStart || now > rxEnd)
    {
        return;
    }

    const uint16_t cellId = GetCellId();
    if (m_firstRxCellId != cellId)
    {
        return;
    }

    const Time rem = rxEnd - now;
    const Time cpTol = GetNormalCpDuration();

    if (!m_isGnb)
    {
        if (m_state != RX_DATA && m_state != RX_DL_CTRL)
        {
            return;
        }

        const bool isIntendedDlData = nrDataRxParams && (nrDataRxParams->cellId == cellId) &&
                                      ((nrDataRxParams->rnti == m_rnti) || !m_hasRnti);
        const bool isServingDlCtrl = dlCtrlRxParams && (dlCtrlRxParams->cellId == cellId);
        if (!isIntendedDlData && !isServingDlCtrl)
        {
            return;
        }

        if (auto uePhy = DynamicCast<NrUePhy>(m_phy); uePhy && uePhy->IsHalfDuplexFdd())
        {
            if (uePhy->HasHdFddUlTxConflict(now, now + duration))
            {
                return;
            }
        }

        // Physical approaching-LEO Doppler contraction (single-hop TR 38.811 Sec. 6.2.1 or
        // two-hop transparent TR 38.821 Sec. 5.1) stays well inside the normal cyclic prefix
        // (TS 38.211 Sec. 4.3.2); cap at half the active burst so genuine scheduling overlaps
        // (>= 1 OFDM symbol) are never masked.
        const Time maxContraction = std::min(cpTol, m_firstRxDuration / 2);
        if (rem > maxContraction)
        {
            return;
        }

        NS_LOG_INFO("Completing Doppler-contracted DL " << m_state << " early by " << rem
                                                        << " before next serving-cell DL burst");
        if (m_state == RX_DATA)
        {
            if (m_endRxDataEvent.IsPending())
            {
                Simulator::Cancel(m_endRxDataEvent);
            }
            EndRxDataInternal(true);
        }
        else
        {
            if (m_endRxCtrlEvent.IsPending())
            {
                Simulator::Cancel(m_endRxCtrlEvent);
            }
            EndRxCtrlInternal(true);
        }
        return;
    }

    // gNB uplink reception: distinguish simultaneous multi-UE OFDMA arrivals near m_firstRxStart
    // from consecutive UL bursts arriving early at the tail of an active reception.
    if (m_state != RX_DATA && m_state != RX_UL_CTRL && m_state != RX_UL_SRS)
    {
        return;
    }

    const bool isServingUlData = nrDataRxParams && (nrDataRxParams->cellId == cellId);
    const bool isServingUlSrs = ulCtrlRxParams && (ulCtrlRxParams->cellId == cellId) &&
                                !ulCtrlRxParams->ctrlMsgList.empty() &&
                                IsOnlySrs(ulCtrlRxParams->ctrlMsgList);
    const bool isServingUlCtrl =
        ulCtrlRxParams && (ulCtrlRxParams->cellId == cellId) && !isServingUlSrs;
    if (!isServingUlData && !isServingUlCtrl && !isServingUlSrs)
    {
        return;
    }

    const Time ulTol = GetUlTaTolerance();
    const bool sameChannelType =
        (isServingUlData && m_state == RX_DATA) || (isServingUlCtrl && m_state == RX_UL_CTRL);
    if (sameChannelType)
    {
        bool distinctUlAllocation = false;
        if (isServingUlData && m_state == RX_DATA)
        {
            if (HasActiveRxDataPsdOverlap(nrDataRxParams->psd) ||
                HasActiveRxDataRnti(nrDataRxParams->rnti))
            {
                distinctUlAllocation = true;
            }
            if (!distinctUlAllocation)
            {
                auto pendIt = m_transportBlocks.find(nrDataRxParams->rnti);
                if (pendIt != m_transportBlocks.end() && !pendIt->second.m_expected.m_isDownlink)
                {
                    auto armIt = m_pendingTbArmTimes.find(nrDataRxParams->rnti);
                    const bool ageOk =
                        (armIt == m_pendingTbArmTimes.end()) ||
                        IsUlExpectedTbTimingCompatible(nrDataRxParams, now, armIt->second);
                    const bool durOk =
                        IsExpectedTbDurationCompatible(pendIt->second.m_expected, duration);
                    if (ageOk && durOk)
                    {
                        const auto& pendSfn = pendIt->second.m_expected.m_sfn;
                        const uint8_t pendSymStart = pendIt->second.m_expected.m_symStart;
                        bool hasActiveUlTb = false;
                        bool matchesActiveTiming = false;
                        for (const auto& [activeRnti, activeTb] : m_activeRxTransportBlocks)
                        {
                            if (activeTb.m_expected.m_isDownlink)
                            {
                                continue;
                            }
                            hasActiveUlTb = true;
                            const auto& activeSfn = activeTb.m_expected.m_sfn;
                            if (activeSfn.GetFrame() == pendSfn.GetFrame() &&
                                activeSfn.GetSubframe() == pendSfn.GetSubframe() &&
                                activeSfn.GetSlot() == pendSfn.GetSlot() &&
                                activeTb.m_expected.m_symStart == pendSymStart)
                            {
                                matchesActiveTiming = true;
                                break;
                            }
                        }
                        if (hasActiveUlTb && !matchesActiveTiming)
                        {
                            distinctUlAllocation = true;
                        }
                    }
                }
            }
        }

        if (!distinctUlAllocation)
        {
            const Time startSkew = now - m_firstRxStart;
            const Time durationDiff = (m_firstRxNominalDuration >= duration)
                                          ? (m_firstRxNominalDuration - duration)
                                          : (duration - m_firstRxNominalDuration);
            if (startSkew <= m_maxTaResidualTolerance && durationDiff <= cpTol && rem > cpTol)
            {
                // Simultaneous multi-UE UL reception within TA residual tolerance; do not flush.
                return;
            }
        }

        const Time tailTol =
            distinctUlAllocation
                ? ((m_firstRxDuration > NanoSeconds(1))
                       ? std::min(ulTol, m_firstRxDuration - NanoSeconds(1))
                       : Time(0))
                : std::min(ulTol, m_firstRxDuration / 2);
        if (rem > tailTol)
        {
            return;
        }
    }
    else
    {
        const Time tailTol = (m_firstRxDuration > NanoSeconds(1))
                                 ? std::min(ulTol, m_firstRxDuration - NanoSeconds(1))
                                 : Time(0);
        if (rem > tailTol)
        {
            return;
        }
    }

    NS_LOG_INFO("Completing Doppler-contracted UL " << m_state << " early by " << rem
                                                    << " before next serving-cell UL burst");
    if (m_state == RX_DATA)
    {
        if (m_endRxDataEvent.IsPending())
        {
            Simulator::Cancel(m_endRxDataEvent);
        }
        EndRxDataInternal(true);
    }
    else if (m_state == RX_UL_CTRL)
    {
        if (m_endRxCtrlEvent.IsPending())
        {
            Simulator::Cancel(m_endRxCtrlEvent);
        }
        EndRxCtrlInternal(true);
    }
    else
    {
        if (m_endRxSrsEvent.IsPending())
        {
            Simulator::Cancel(m_endRxSrsEvent);
        }
        EndRxSrsInternal(true);
    }
}

void
NrSpectrumPhy::TrackDeferredRxEvent(EventId event)
{
    m_deferredRxEvents.erase(std::remove_if(m_deferredRxEvents.begin(),
                                            m_deferredRxEvents.end(),
                                            [](const EventId& ev) { return !ev.IsPending(); }),
                             m_deferredRxEvents.end());
    m_deferredRxEvents.push_back(event);
}

void
NrSpectrumPhy::TrackEndTxEvent(EventId event)
{
    m_endTxEvents.erase(std::remove_if(m_endTxEvents.begin(),
                                       m_endTxEvents.end(),
                                       [](const EventId& ev) { return !ev.IsPending(); }),
                        m_endTxEvents.end());
    m_endTxEvents.push_back(event);
}

void
NrSpectrumPhy::StartRxData(const Ptr<NrSpectrumSignalParametersDataFrame>& params)
{
    StartRxDataInternal(params, Simulator::Now() + params->duration, false);
}

void
NrSpectrumPhy::StartRxDataInternal(const Ptr<NrSpectrumSignalParametersDataFrame>& params,
                                   Time signalEnd,
                                   bool isDeferred)
{
    NS_LOG_FUNCTION(this << signalEnd << isDeferred);

    const Time now = Simulator::Now();

    if (!m_isGnb)
    {
        if (auto uePhy = DynamicCast<NrUePhy>(m_phy); uePhy && uePhy->IsHalfDuplexFdd())
        {
            const Time rxStart = now;
            const Time rxEnd = rxStart + params->duration;
            if (uePhy->HasHdFddUlTxConflict(rxStart, rxEnd))
            {
                NS_LOG_DEBUG(
                    "HD-FDD UE RF switch in UL TX/guard; ignoring overlapping DL DATA signal");
                if (m_hasRnti && params->cellId == GetCellId() && params->rnti == m_rnti)
                {
                    m_transportBlocks.erase(m_rnti);
                    m_pendingTbArmTimes.erase(m_rnti);
                }
                return;
            }
            if (!m_hasRnti || params->cellId != GetCellId() || params->rnti != m_rnti ||
                (!m_transportBlocks.contains(m_rnti) && !uePhy->HasScheduledDlDataInCurrentSlot()))
            {
                NS_LOG_DEBUG("HD-FDD UE has no scheduled PDSCH TB in this slot; ignoring DL DATA");
                return;
            }
            uePhy->RecordHdFddDlRx(rxStart, rxEnd);
        }
    }

    if (!isDeferred)
    {
        m_rxDataTrace(m_phy->GetCurrentSfnSf(),
                      params->psd,
                      params->duration,
                      m_phy->GetBwpId(),
                      m_phy->GetCellId());
    }

    if (isDeferred && signalEnd <= now)
    {
        NS_LOG_WARN("NrSpectrumPhy::StartRxData: dropping UL DATA already ended during "
                    "TA-tolerance deferral (signalEnd="
                    << signalEnd.As(Time::US) << " now=" << now.As(Time::US) << ")");
        return;
    }

    const Time remainingDuration = isDeferred ? (signalEnd - now) : params->duration;

    switch (m_state)
    {
    case TX:
        if (m_isGnb) // I am gNB. We are here because some of my rebellious UEs is transmitting
                     // at the same time as me. -> invalid state.
        {
            NS_FATAL_ERROR("gNB transmission overlaps in time with UE transmission. CellId:"
                           << params->cellId);
        }
        else // I am UE, and while I am transmitting, someone else also transmits. If we are
             // transmitting on orthogonal TX PSDs then this is most probably valid situation
             // (UEs transmitting to gNB).
        {
            // Sanity check, that we do not transmit on the same RBs; this sanity check will not
            // be the same for sidelink/V2X
            if (Sum((*m_txPsd) * (*params->psd)) != 0)
            {
                // Stale transmission overlap during handover: log and ignore
                // rather than crashing. This can occur when old MAC scheduling
                // state persists during CONNECTED_HANDOVER.
                NS_LOG_WARN("Stale overlapping transmission detected during handover. "
                            "Ignoring overlapping RX. cellId:"
                            << params->cellId);
                return;
            }
        }
        break;
    case RX_DL_CTRL:
        /* no break */
    case RX_UL_CTRL:
        /* no break */
    case RX_UL_SRS:
        if (m_isGnb && m_maxTaResidualTolerance > Time(0))
        {
            const Time rxEnd = m_firstRxStart + m_firstRxDuration;
            const Time rem = (rxEnd >= now) ? (rxEnd - now) : Time(0);
            if (rem <= m_maxTaResidualTolerance)
            {
                const Time wakeTime = now + rem + NanoSeconds(1);
                if (wakeTime >= signalEnd)
                {
                    NS_LOG_WARN("NrSpectrumPhy::StartRxData: dropping UL DATA that expires before "
                                "active CTRL/SRS finishes (signalEnd="
                                << signalEnd.As(Time::US) << " wakeTime=" << wakeTime.As(Time::US)
                                << ")");
                    return;
                }
                TrackDeferredRxEvent(Simulator::Schedule(rem + NanoSeconds(1),
                                                         &NrSpectrumPhy::StartRxDataInternal,
                                                         this,
                                                         params,
                                                         signalEnd,
                                                         true));
                return;
            }
            NS_LOG_WARN("NrSpectrumPhy::StartRxData: dropping UL DATA overlapping CTRL/SRS "
                        "(rem=" << rem.As(Time::US) << ")");
            return;
        }
        NS_FATAL_ERROR("Cannot receive DATA while receiving CTRL.");
        break;
    case CCA_BUSY:
        NS_LOG_INFO("Start receiving DATA while in CCA_BUSY state.");
        /* no break */
    case RX_DATA: // RX_DATA while RX_DATA is possible with OFDMA, i.e. gNB receives from
                  // multiple UEs at the same time
        /* no break */
    case IDLE: {
        // During handover, the UE should only receive signals from its current
        // serving cell. Ignore signals from other cells to prevent the interference
        // model from crashing due to overlapping non-orthogonal signals from
        // source and target gNBs.
        if (!m_isGnb && params->cellId != GetCellId())
        {
            NS_LOG_WARN("NrSpectrumPhy::StartRxData: ignoring signal from cellId:"
                        << params->cellId << " (UE serving cellId:" << GetCellId() << ")");
            return;
        }
        // Only the first reception schedules EndRxData, and the SINR of every simultaneously
        // decoded signal is integrated over that single window, so all of them must be
        // time-aligned. A misaligned signal can arrive when the cell/RNTI identity changes in
        // the middle of an ongoing reception (handover or RLF re-synchronisation): the
        // in-flight reception is not aborted, so the next allocation from the new cell, which
        // generally starts on a different symbol and spans a different number of symbols,
        // reaches this point while a reception is still open. Decline to decode it rather than
        // corrupting the interference window; its power is still accounted for, because
        // AddSignalMimo() has already registered it as interference in StartRx().
        // On gNB UL, tolerate sub-normal-CP duration differences caused by per-UE NTN
        // slot-boundary clipping (3GPP TS 38.211 Sec. 4.3.2); on UE DL, keep exact equality
        // for handover rejection. Since normal CP is << 1 OFDM symbol, differing symbol counts
        // are still rejected in both directions.
        const Time maxDurationDiff = m_isGnb ? GetNormalCpDuration() : Time(0);
        if (m_state == RX_DATA)
        {
            const Time startSkew =
                (now >= m_firstRxStart) ? (now - m_firstRxStart) : (m_firstRxStart - now);
            const Time durationDiff = (m_firstRxNominalDuration >= params->duration)
                                          ? (m_firstRxNominalDuration - params->duration)
                                          : (params->duration - m_firstRxNominalDuration);
            if ((startSkew > m_maxTaResidualTolerance) || (durationDiff > maxDurationDiff))
            {
                NS_LOG_WARN("NrSpectrumPhy::StartRxData: discarding misaligned signal from cellId:"
                            << params->cellId << " rnti:" << params->rnti
                            << " (firstRxStart:" << m_firstRxStart.As(Time::US)
                            << " now:" << now.As(Time::US)
                            << " firstRxDuration:" << m_firstRxDuration.As(Time::US)
                            << " firstRxNominalDuration:" << m_firstRxNominalDuration.As(Time::US)
                            << " duration:" << params->duration.As(Time::US) << ")");
                return;
            }
            if (m_isGnb &&
                (HasActiveRxDataPsdOverlap(params->psd) || HasActiveRxDataRnti(params->rnti)))
            {
                NS_LOG_WARN("NrSpectrumPhy::StartRxData: rejecting overlapping UL DATA from "
                            "cellId:"
                            << params->cellId << " rnti:" << params->rnti
                            << " (PSD overlap or duplicate active RNTI; kept as interference "
                               "only)");
                return;
            }
        }

        m_interferenceData->StartRxMimo(params);

        const Time origSignalStart = isDeferred ? (signalEnd - params->duration) : now;
        if (m_state == IDLE || m_state == CCA_BUSY)
        {
            // first transmission, i.e., we're IDLE and we start RX
            m_firstRxStart = now;
            m_firstRxDuration = remainingDuration;
            m_firstRxNominalDuration = params->duration;
            m_firstRxCellId = params->cellId;
            m_activeRxDataSignals.clear();
            m_activeRxTransportBlocks.clear();
            m_activeRxTbArmTimes.clear();
            NS_LOG_LOGIC(this << " scheduling EndRx with delay " << remainingDuration.GetSeconds()
                              << "s");

            m_endRxDataEvent =
                Simulator::Schedule(remainingDuration, &NrSpectrumPhy::EndRxData, this);
        }
        else
        {
            NS_ASSERT(m_state == RX_DATA);
            // sanity check: simultaneous receptions must be aligned within m_maxTaResidualTolerance
            const Time startSkew =
                (now >= m_firstRxStart) ? (now - m_firstRxStart) : (m_firstRxStart - now);
            const Time durationDiff = (m_firstRxNominalDuration >= params->duration)
                                          ? (m_firstRxNominalDuration - params->duration)
                                          : (params->duration - m_firstRxNominalDuration);
            NS_ASSERT((startSkew <= m_maxTaResidualTolerance) &&
                      (durationDiff <= maxDurationDiff));
        }

        m_activeRxDataSignals.push_back(ActiveRxDataSignal{params, origSignalStart});
        if (m_isGnb)
        {
            BindPendingTbToActiveRx(params, origSignalStart);
        }
        ChangeState(RX_DATA, remainingDuration);

        if (params->packetBurst && !params->packetBurst->GetPackets().empty())
        {
            m_rxPacketBurstList.push_back(params->packetBurst);
        }
        // NS_LOG_DEBUG (this << " insert msgs " << params->ctrlMsgList.size ());
        m_rxControlMessageList.insert(m_rxControlMessageList.end(),
                                      params->ctrlMsgList.begin(),
                                      params->ctrlMsgList.end());

        NS_LOG_LOGIC(this << " numSimultaneousRxEvents = " << m_rxPacketBurstList.size());
    }
    break;
    default:
        NS_FATAL_ERROR("Programming Error: Unknown State");
    }
}

void
NrSpectrumPhy::StartRxDlCtrl(const Ptr<NrSpectrumSignalParametersDlCtrlFrame>& params)
{
    // The current code of this function assumes:
    // that this function is called only when cellId = m_cellId, which means
    // that UE can start to receive DL CTRL only from its own cellId,
    // and CTRL from other cellIds will be ignored
    NS_LOG_FUNCTION(this);
    NS_ASSERT(params->cellId == GetCellId() && !m_isGnb);
    // RDF: method currently supports Downlink control only!
    switch (m_state)
    {
    case TX:
        NS_FATAL_ERROR("Cannot RX while TX.");
        break;
    case RX_DATA:
        NS_FATAL_ERROR("Cannot RX CTRL while receiving DATA.");
        break;
    case RX_DL_CTRL:
        NS_FATAL_ERROR("Cannot RX DL CTRL while already receiving DL CTRL.");
        break;
    case RX_UL_CTRL:
        /* no break */
    case RX_UL_SRS:
        NS_FATAL_ERROR("UE should never be in RX_UL_CTRL or RX_UL_SRS state.");
        break;
    case CCA_BUSY:
        NS_LOG_INFO("Start receiving CTRL while channel in CCA_BUSY state.");
        /* no break */
    case IDLE: {
        NS_ASSERT(m_rxControlMessageList.empty());
        NS_LOG_LOGIC(this << "receiving DL CTRL from cellId:" << params->cellId
                          << "and scheduling EndRx with delay " << params->duration);
        m_firstRxStart = Simulator::Now();
        m_firstRxDuration = params->duration;
        m_firstRxNominalDuration = params->duration;
        m_firstRxCellId = params->cellId;
        m_activeRxCtrlSignals.clear();
        m_activeRxCtrlSignals.push_back(params);
        // Track actual received DL CTRL end time (accounts for non-zero propagation delay)
        m_ctrlEndTime = Simulator::Now() + params->duration;
        if (auto uePhy = DynamicCast<NrUePhy>(m_phy); uePhy && uePhy->IsHalfDuplexFdd())
        {
            const Time rxStart = Simulator::Now();
            const Time rxEnd = rxStart + params->duration;
            if (!uePhy->HasHdFddUlTxConflict(rxStart, rxEnd))
            {
                for (const auto& ctrlMsg : params->ctrlMsgList)
                {
                    if (uePhy->IsDlCtrlMsgRelevantForHdFdd(ctrlMsg))
                    {
                        uePhy->RecordHdFddDlRx(rxStart, rxEnd);
                        break;
                    }
                }
            }
        }
        // store the DCIs
        m_rxControlMessageList = params->ctrlMsgList;
        m_endRxCtrlEvent = Simulator::Schedule(params->duration, &NrSpectrumPhy::EndRxCtrl, this);
        ChangeState(RX_DL_CTRL, params->duration);
        break;
    }
    default: {
        NS_FATAL_ERROR("Unknown state.");
        break;
    }
    }
}

void
NrSpectrumPhy::StartRxUlCtrl(const Ptr<NrSpectrumSignalParametersUlCtrlFrame>& params)
{
    StartRxUlCtrlInternal(params, Simulator::Now() + params->duration, false);
}

void
NrSpectrumPhy::StartRxUlCtrlInternal(const Ptr<NrSpectrumSignalParametersUlCtrlFrame>& params,
                                     Time signalEnd,
                                     bool isDeferred)
{
    // The current code of this function assumes:
    // 1) that this function is called only when cellId = m_cellId
    // 2) this function should be only called for gNB, only gNB should enter into reception of
    // UL CTRL signals 3) gNB can receive simultaneously signals from various UEs
    NS_LOG_FUNCTION(this << signalEnd << isDeferred);
    NS_ASSERT(params->cellId == GetCellId() && m_isGnb);

    const Time now = Simulator::Now();
    if (isDeferred && signalEnd <= now)
    {
        NS_LOG_WARN("NrSpectrumPhy::StartRxUlCtrl: dropping UL CTRL already ended during "
                    "TA-tolerance deferral (signalEnd="
                    << signalEnd.As(Time::US) << " now=" << now.As(Time::US) << ")");
        return;
    }

    const Time remainingDuration = isDeferred ? (signalEnd - now) : params->duration;

    auto tryDeferUlCtrl = [&](const char* activeLabel) -> bool {
        if (!m_isGnb || m_maxTaResidualTolerance <= Time(0))
        {
            return false;
        }
        const Time rxEnd = m_firstRxStart + m_firstRxDuration;
        const Time rem = (rxEnd >= now) ? (rxEnd - now) : Time(0);
        if (rem <= m_maxTaResidualTolerance)
        {
            const Time wakeTime = now + rem + NanoSeconds(1);
            if (wakeTime >= signalEnd)
            {
                NS_LOG_WARN("NrSpectrumPhy::StartRxUlCtrl: dropping UL CTRL that expires before "
                            "active "
                            << activeLabel << " finishes (signalEnd=" << signalEnd.As(Time::US)
                            << " wakeTime=" << wakeTime.As(Time::US) << ")");
                return true;
            }
            TrackDeferredRxEvent(Simulator::Schedule(rem + NanoSeconds(1),
                                                     &NrSpectrumPhy::StartRxUlCtrlInternal,
                                                     this,
                                                     params,
                                                     signalEnd,
                                                     true));
            return true;
        }
        NS_LOG_WARN("NrSpectrumPhy::StartRxUlCtrl: dropping UL CTRL overlapping "
                    << activeLabel << " (rem=" << rem.As(Time::US) << ")");
        return true;
    };

    // RDF: method currently supports Uplink control only!
    switch (m_state)
    {
    case TX:
        NS_FATAL_ERROR("Cannot RX UL CTRL while TX.");
        break;
    case RX_DATA:
        if (tryDeferUlCtrl("DATA"))
        {
            return;
        }
        NS_FATAL_ERROR("Cannot RX UL CTRL while receiving DATA.");
        break;
    case RX_UL_SRS:
        if (tryDeferUlCtrl("SRS"))
        {
            return;
        }
        NS_FATAL_ERROR("Cannot start RX UL CTRL while already receiving SRS.");
        break;
    case RX_DL_CTRL:
        NS_FATAL_ERROR("gNB should not be in RX_DL_CTRL state.");
        break;
    case CCA_BUSY:
        NS_LOG_INFO("Start receiving UL CTRL while channel in CCA_BUSY state.");
        /* no break */
    case RX_UL_CTRL:
        /* no break */
    case IDLE: {
        // at the gNB we can receive more UL CTRL signals simultaneously
        if (m_state == IDLE || m_state == CCA_BUSY)
        {
            // first transmission, i.e., we're IDLE and we start RX
            NS_ASSERT(m_rxControlMessageList.empty());
            m_firstRxStart = now;
            m_firstRxDuration = remainingDuration;
            m_firstRxNominalDuration = params->duration;
            m_firstRxCellId = params->cellId;
            m_activeRxCtrlSignals.clear();
            m_activeRxCtrlSignals.push_back(params);
            NS_LOG_LOGIC(this << " scheduling EndRx with delay " << remainingDuration);
            // store the DCIs
            m_rxControlMessageList = params->ctrlMsgList;
            m_endRxCtrlEvent =
                Simulator::Schedule(remainingDuration, &NrSpectrumPhy::EndRxCtrl, this);
            ChangeState(RX_UL_CTRL, remainingDuration);
        }
        else // already in RX_UL_CTRL state, just add new CTRL messages from other UE
        {
            const Time startSkew =
                (now >= m_firstRxStart) ? (now - m_firstRxStart) : (m_firstRxStart - now);
            const Time durationDiff = (m_firstRxNominalDuration >= params->duration)
                                          ? (m_firstRxNominalDuration - params->duration)
                                          : (params->duration - m_firstRxNominalDuration);
            if (startSkew <= m_maxTaResidualTolerance && durationDiff <= GetNormalCpDuration())
            {
                m_activeRxCtrlSignals.push_back(params);
                m_rxControlMessageList.insert(m_rxControlMessageList.end(),
                                              params->ctrlMsgList.begin(),
                                              params->ctrlMsgList.end());
            }
            else
            {
                NS_LOG_WARN("NrSpectrumPhy::StartRxUlCtrl: dropping UL CTRL outside TA tolerance "
                            "(skew=" << startSkew.As(Time::US)
                                     << ", durationDiff=" << durationDiff.As(Time::US) << ")");
            }
        }
        break;
    }
    default: {
        NS_FATAL_ERROR("unknown state");
        break;
    }
    }
}

void
NrSpectrumPhy::StartRxSrs(const Ptr<NrSpectrumSignalParametersUlCtrlFrame>& params)
{
    StartRxSrsInternal(params, Simulator::Now() + params->duration, false);
}

void
NrSpectrumPhy::StartRxSrsInternal(const Ptr<NrSpectrumSignalParametersUlCtrlFrame>& params,
                                  Time signalEnd,
                                  bool isDeferred)
{
    NS_LOG_FUNCTION(this << signalEnd << isDeferred);
    // The current code of this function assumes:
    // 1) that this function is called only when cellId = m_cellId
    // 2) this function should be only called for gNB, only gNB should enter into reception of
    // UL SRS signals 3) SRS should be received only one at a time, otherwise this function
    // should assert 4) CTRL message list contains only one message and that one is SRS CTRL
    // message
    NS_ASSERT(params->cellId == GetCellId() && m_isGnb && params->ctrlMsgList.size() == 1 &&
              (*params->ctrlMsgList.begin())->GetMessageType() == NrControlMessage::SRS);

    const Time now = Simulator::Now();
    if (isDeferred && signalEnd <= now)
    {
        NS_LOG_WARN("NrSpectrumPhy::StartRxSrs: dropping UL SRS already ended during "
                    "TA-tolerance deferral (signalEnd="
                    << signalEnd.As(Time::US) << " now=" << now.As(Time::US) << ")");
        return;
    }

    const Time remainingDuration = isDeferred ? (signalEnd - now) : params->duration;

    auto tryDeferSrs = [&](const char* activeLabel) -> bool {
        if (!m_isGnb || m_maxTaResidualTolerance <= Time(0))
        {
            return false;
        }
        const Time rxEnd = m_firstRxStart + m_firstRxDuration;
        const Time rem = (rxEnd >= now) ? (rxEnd - now) : Time(0);
        if (rem <= m_maxTaResidualTolerance)
        {
            const Time wakeTime = now + rem + NanoSeconds(1);
            if (wakeTime >= signalEnd)
            {
                NS_LOG_WARN("NrSpectrumPhy::StartRxSrs: dropping UL SRS that expires before active "
                            << activeLabel << " finishes (signalEnd=" << signalEnd.As(Time::US)
                            << " wakeTime=" << wakeTime.As(Time::US) << ")");
                return true;
            }
            TrackDeferredRxEvent(Simulator::Schedule(rem + NanoSeconds(1),
                                                     &NrSpectrumPhy::StartRxSrsInternal,
                                                     this,
                                                     params,
                                                     signalEnd,
                                                     true));
            return true;
        }
        NS_LOG_WARN("NrSpectrumPhy::StartRxSrs: dropping UL SRS overlapping "
                    << activeLabel << " (rem=" << rem.As(Time::US) << ")");
        return true;
    };

    if (m_state == RX_UL_SRS)
    {
        if (tryDeferSrs("SRS"))
        {
            return;
        }
        NS_FATAL_ERROR("Cannot start RX SRS while already receiving SRS.");
    }

    switch (m_state)
    {
    case TX:
        NS_FATAL_ERROR("Cannot RX SRS while TX.");
        break;
    case RX_DATA:
        if (tryDeferSrs("DATA"))
        {
            return;
        }
        NS_FATAL_ERROR("Cannot RX SRS while receiving DATA.");
        break;
    case RX_DL_CTRL:
        NS_FATAL_ERROR("gNB should not be in RX_DL_CTRL state.");
        break;
    case RX_UL_CTRL:
        if (tryDeferSrs("UL CTRL"))
        {
            return;
        }
        NS_FATAL_ERROR(
            "gNB should not receive simultaneously non SRS and SRS uplink control signals");
        break;
    case CCA_BUSY:
        NS_LOG_INFO("Start receiving UL SRS while channel in CCA_BUSY state.");
        /* no break */
    case IDLE: {
        // at the gNB we can receive only one SRS at a time, and the only allowed states before
        // starting it are IDLE or BUSY
        m_interferenceSrs->StartRxMimo(params);
        // first transmission, i.e., we're IDLE and we start RX, CTRL message list should be
        // empty
        NS_ASSERT(m_rxControlMessageList.empty());
        m_firstRxStart = now;
        m_firstRxDuration = remainingDuration;
        m_firstRxNominalDuration = params->duration;
        m_firstRxCellId = params->cellId;
        m_activeRxSrsSignals.clear();
        m_activeRxSrsSignals.push_back(params);
        NS_LOG_LOGIC(this << " scheduling EndRx for SRS signal reception with delay "
                          << remainingDuration);
        // store the SRS message in the CTRL message list
        m_rxControlMessageList = params->ctrlMsgList;
        m_endRxSrsEvent = Simulator::Schedule(remainingDuration, &NrSpectrumPhy::EndRxSrs, this);
        ChangeState(RX_UL_SRS, remainingDuration);
    }
    break;
    default: {
        // not allowed state for starting the SRS reception
        NS_FATAL_ERROR("Not allowed state for starting SRS reception.");
        break;
    }
    }
}

uint16_t
NrSpectrumPhy::GetCellId() const
{
    return m_phy->GetCellId();
}

uint16_t
NrSpectrumPhy::GetBwpId() const
{
    return m_phy->GetBwpId();
}

bool
NrSpectrumPhy::IsGnb() const
{
    return m_isGnb;
}

void
NrSpectrumPhy::SetIsGnb(bool isGnb)
{
    m_isGnb = isGnb;
}

void
NrSpectrumPhy::SetNtnDopplerModel(Ptr<NrNtnDopplerModel> model)
{
    m_ntnDopplerModel = model;
}

Ptr<NrNtnDopplerModel>
NrSpectrumPhy::GetNtnDopplerModel() const
{
    return m_ntnDopplerModel;
}

void
NrSpectrumPhy::SetFeederSnrCallback(FeederSnrCallback cb)
{
    m_feederSnrCallback = cb;
}

void
NrSpectrumPhy::SetFixedFeederSnrLinear(double snrLinear)
{
    m_fixedFeederSnrLinear = snrLinear;
}

double
NrSpectrumPhy::GetFeederSnrLinear(Ptr<const MobilityModel> txMob,
                                  Ptr<const MobilityModel> rxMob) const
{
    if (!m_feederSnrCallback.IsNull())
    {
        return m_feederSnrCallback(txMob, rxMob);
    }
    return m_fixedFeederSnrLinear;
}

void
NrSpectrumPhy::NotifyFeederSwitchover()
{
    NS_LOG_FUNCTION(this);
    ++m_feederSwitchoverEpoch;
    m_lastFeederSwitchoverTime = Simulator::Now();
}

uint64_t
NrSpectrumPhy::GetFeederSwitchoverEpoch() const
{
    return m_feederSwitchoverEpoch;
}

Time
NrSpectrumPhy::GetLastFeederSwitchoverTime() const
{
    return m_lastFeederSwitchoverTime;
}

void
NrSpectrumPhy::ChangeState(State newState, Time duration)
{
    NS_LOG_LOGIC(this << " change state: " << m_state << " -> " << newState);
    m_state = newState;

    if (newState == RX_DATA || newState == RX_DL_CTRL || newState == RX_UL_CTRL || newState == TX ||
        newState == CCA_BUSY)
    {
        m_channelOccupied(duration);
    }
}

void
NrSpectrumPhy::EndTx()
{
    NS_LOG_FUNCTION(this);

    // In case of OFDMA DL, this function will be called multiple times, after each transmission
    // to a different UE. In the first call to this function, m_state is changed to IDLE.
    NS_ASSERT_MSG(m_state == TX, "In EndTx() but state is not TX; state: " << m_state);
    NS_LOG_DEBUG("Number of active transmissions (before decrement): " << m_activeTransmissions);
    NS_ASSERT_MSG(m_activeTransmissions, "Ending Tx but no active transmissions");
    m_activeTransmissions--;

    // change to BUSY or IDLE mode when this is the end of the last transmission
    if (m_activeTransmissions == 0)
    {
        m_endTxEvents.clear();
        // if in unlicensed mode check after transmission if we are in IDLE or CCA_BUSY mode
        if (m_unlicensedMode)
        {
            MaybeCcaBusy();
        }
        else
        {
            ChangeState(IDLE, Seconds(0));
        }
    }
}

std::vector<MimoSinrChunk>
NrSpectrumPhy::GetMimoSinrForRnti(uint16_t rnti, uint8_t rank)
{
    // Filter chunks by the RNTI of the expected TB and by the cell they were received from.
    // For DL, this step selects only the RX signals that were sent towards this UE. For UL, it
    // selects only signals that were sent from the UE that is currently being decoded.
    //
    // The cell must be part of the match: RNTIs are allocated per cell and reused, so after a
    // handover a chunk measured against the previous cell can carry the same RNTI as a
    // transport block now expected from the new one. Averaging those together mixes unrelated
    // signals, and because the two cells may have granted different ranks it also produces a
    // SINR matrix whose row count disagrees with the expected rank.
    std::vector<MimoSinrChunk> res;
    for (const auto& chunk : m_mimoSinrPerceived)
    {
        if (chunk.rnti == rnti && chunk.cellId == GetCellId())
        {
            res.emplace_back(chunk);
        }
    }
    if (res.empty())
    {
        // No received signal found, create all-zero SINR matrix with minimum duration
        NS_LOG_WARN("Did not find any SINR matrix matching the current UE's RNTI "
                    << rnti << " and cellId " << GetCellId());
        auto sinrMat = NrSinrMatrix{rank, m_rxSpectrumModel->GetNumBands()};
        auto dur = NanoSeconds(1);
        res.emplace_back(MimoSinrChunk{sinrMat, rnti, GetCellId(), dur});
    }
    return res;
}

void
TransportBlockInfo::UpdatePerceivedSinr(const SpectrumValue& perceivedSinr,
                                        const std::vector<int>& rbMap)
{
    m_sinrAvg = 0.0;
    m_sinrMin = 99999999999;
    for (const auto& rbIndex : rbMap)
    {
        m_sinrAvg += perceivedSinr.ValuesAt(rbIndex);
        if (perceivedSinr.ValuesAt(rbIndex) < m_sinrMin)
        {
            m_sinrMin = perceivedSinr.ValuesAt(rbIndex);
        }
    }

    m_sinrAvg = m_sinrAvg / rbMap.size();

    NS_LOG_INFO("Finishing RX, sinrAvg=" << m_sinrAvg << " sinrMin=" << m_sinrMin
                                         << " SinrAvg (dB) " << 10 * log(m_sinrAvg) / log(10));
}

void
NrSpectrumPhy::CheckTransportBlockCorruptionStatus()
{
    auto& transportBlocks =
        (m_isGnb && m_isEvaluatingEndRxData) ? m_activeRxTransportBlocks : m_transportBlocks;
    for (auto& tbIt : transportBlocks)
    {
        auto rnti = tbIt.first;
        auto& tbInfo = tbIt.second;
        const bool isDl = tbInfo.m_expected.m_isDownlink;
        const uint8_t harqProcId = tbInfo.m_expected.m_harqProcessId;

        tbInfo.UpdatePerceivedSinr(m_sinrPerceived, tbInfo.m_expected.m_rbBitmap);

        // A new transmission (toggled 1-bit NDI or legacy NDI == 1) must not soft-combine with
        // history left on this HARQ process by an earlier corrupted transport block, and must
        // clear any prior decoded status so the new TB can be delivered. Keep this reset ahead
        // of the empty-burst check so empty-burst EndRxData() calls and direct unit tests always
        // flush stale state.
        if (m_harqPhyModule.IsNewTransmission(isDl,
                                              rnti,
                                              harqProcId,
                                              tbInfo.m_expected.m_hasNdiToggle,
                                              tbInfo.m_expected.m_ndiToggle,
                                              tbInfo.m_expected.m_ndi))
        {
            ResetHarqProcess(isDl,
                             rnti,
                             harqProcId,
                             tbInfo.m_expected.m_hasNdiToggle,
                             tbInfo.m_expected.m_ndiToggle);
            tbInfo.m_isAlreadyDecoded = false;
        }

        if (m_rxPacketBurstList.empty())
        {
            continue;
        }

        if (m_harqPhyModule.IsHarqProcessDecoded(isDl, rnti, harqProcId))
        {
            // 3GPP TS 38.321 clause 5.3.2.2 / 5.4.2.2: a retransmission (untoggled NDI) of an
            // already-decoded TB is not re-decoded, does not modify the soft buffer, and
            // must not be re-delivered to upper layers.
            tbInfo.m_isAlreadyDecoded = true;
            tbInfo.m_isCorrupted = false;
            continue;
        }

        if (!m_dataErrorModelEnabled)
        {
            continue;
        }

        const NrErrorModel::NrErrorModelHistory& harqInfoList =
            m_harqPhyModule.GetHarqProcessInfoDlUl(isDl, rnti, harqProcId);

        NS_ABORT_MSG_IF(!m_errorModelType.IsChildOf(NrErrorModel::GetTypeId()),
                        "The error model must be a child of NrErrorModel");

        if (!m_errorModel)
        {
            ObjectFactory emFactory;
            emFactory.SetTypeId(m_errorModelType);
            m_errorModel = DynamicCast<NrErrorModel>(emFactory.Create());
            NS_ABORT_IF(m_errorModel == nullptr);
        }

        // Output is the output of the error model. From the TBLER we decide
        // if the entire TB is corrupted or not

        if (!m_mimoSinrPerceived.empty())
        {
            // The received signal information supports MIMO
            const auto& expectedTb = tbInfo.m_expected;
            auto sinrChunks = GetMimoSinrForRnti(expectedTb.m_rnti, expectedTb.m_rank);
            NS_ASSERT(!sinrChunks.empty());

            // Report the SINR the error model decodes with, i.e. the per-layer post-equalization
            // SINR, instead of the SISO SINR computed from the received PSD
            tbInfo.UpdatePerceivedSinr(
                m_errorModel->ComputeAvgSinrMimo(sinrChunks).GetVectorizedSpecVal(),
                m_errorModel->CreateVectorizedRbMap(expectedTb.m_rbBitmap, expectedTb.m_rank));

            tbInfo.m_outputOfEM = m_errorModel->GetTbDecodificationStatsMimo(sinrChunks,
                                                                             expectedTb.m_rbBitmap,
                                                                             expectedTb.m_tbSize,
                                                                             expectedTb.m_mcs,
                                                                             expectedTb.m_rank,
                                                                             harqInfoList);
        }
        else
        {
            // SISO code, required only when there is no NrMimoChunkProcessor
            // TODO: change nr-uplink-power-control-test to create a 3gpp channel, and remove this
            // code
            tbInfo.m_outputOfEM =
                m_errorModel->GetTbDecodificationStats(m_sinrPerceived,
                                                       tbInfo.m_expected.m_rbBitmap,
                                                       tbInfo.m_expected.m_tbSize,
                                                       tbInfo.m_expected.m_mcs,
                                                       harqInfoList);
        }

        tbInfo.m_isCorrupted = m_random->GetValue() <= tbInfo.m_outputOfEM->m_tbler;

        if (tbInfo.m_isCorrupted)
        {
            NS_LOG_INFO(
                "RNTI " << rnti << " processId " << +tbInfo.m_expected.m_harqProcessId << " size "
                        << tbInfo.m_expected.m_tbSize << " mcs "
                        << (uint32_t)tbInfo.m_expected.m_mcs << "rank" << +tbInfo.m_expected.m_rank
                        << " bitmap " << tbInfo.m_expected.m_rbBitmap.size()
                        << " rv from MAC: " << +tbInfo.m_expected.m_rv
                        << " elements in the history: " << harqInfoList.size() << " TBLER "
                        << tbInfo.m_outputOfEM->m_tbler << " corrupted " << tbInfo.m_isCorrupted);
        }
    }
}

void
NrSpectrumPhy::UpdateHarqProcessStatus(uint16_t rnti, const TransportBlockInfo& tbInfo)
{
    const bool isDl = tbInfo.m_expected.m_isDownlink;
    const uint8_t harqProcId = tbInfo.m_expected.m_harqProcessId;

    if (!tbInfo.m_isCorrupted)
    {
        NS_LOG_DEBUG("Reset " << (isDl ? "Dl" : "Ul") << " process: " << +harqProcId << " for RNTI "
                              << rnti);
        m_harqPhyModule.IndicateHarqProcessDecoded(isDl, rnti, harqProcId);
        if (isDl)
        {
            m_harqPhyModule.ResetDlHarqProcessStatus(rnti, harqProcId);
        }
        else
        {
            m_harqPhyModule.ResetUlHarqProcessStatus(rnti, harqProcId);
        }
    }
    else if (tbInfo.m_outputOfEM)
    {
        NS_LOG_DEBUG("Update " << (isDl ? "Dl" : "Ul") << " process: " << +harqProcId
                               << " for RNTI " << rnti);
        if (isDl)
        {
            m_harqPhyModule.UpdateDlHarqProcessStatus(rnti, harqProcId, tbInfo.m_outputOfEM);
        }
        else
        {
            m_harqPhyModule.UpdateUlHarqProcessStatus(rnti, harqProcId, tbInfo.m_outputOfEM);
        }
    }
}

void
NrSpectrumPhy::SendUlHarqFeedback(uint16_t rnti, TransportBlockInfo& tbInfo)
{
    // Generate the feedback
    UlHarqInfo harqUlInfo;
    harqUlInfo.m_rnti = rnti;
    harqUlInfo.m_tpc = 0;
    harqUlInfo.m_harqProcessId = tbInfo.m_expected.m_harqProcessId;
    harqUlInfo.m_tbGenId = tbInfo.m_expected.m_tbGenId;
    harqUlInfo.m_numRetx = tbInfo.m_expected.m_rv;
    if (tbInfo.m_isCorrupted)
    {
        harqUlInfo.m_receptionStatus = UlHarqInfo::NotOk;
    }
    else
    {
        harqUlInfo.m_receptionStatus = UlHarqInfo::Ok;
    }

    // Send the feedback
    m_phyUlHarqFeedbackCallback(harqUlInfo);
}

DlHarqInfo
NrSpectrumPhy::SendDlHarqFeedback(uint16_t rnti, TransportBlockInfo& tbInfo)
{
    // Generate the feedback
    DlHarqInfo harqDlInfo;
    harqDlInfo.m_rnti = rnti;
    harqDlInfo.m_harqProcessId = tbInfo.m_expected.m_harqProcessId;
    harqDlInfo.m_tbGenId = tbInfo.m_expected.m_tbGenId;
    harqDlInfo.m_numRetx = tbInfo.m_expected.m_rv;
    harqDlInfo.m_bwpIndex = GetBwpId();
    harqDlInfo.m_sfn = tbInfo.m_expected.m_sfn;
    harqDlInfo.m_hasSfn = true;
    if (tbInfo.m_isCorrupted)
    {
        harqDlInfo.m_harqStatus = DlHarqInfo::NACK;
    }
    else
    {
        harqDlInfo.m_harqStatus = DlHarqInfo::ACK;
    }

    // Send the feedback
    m_phyDlHarqFeedbackCallback(harqDlInfo);

    return harqDlInfo;
}

void
NrSpectrumPhy::ProcessReceivedPacketBurst()
{
    NS_LOG_FUNCTION(this);
    // Move received bursts and expected TB state out before invoking callbacks so any callback
    // that immediately arms the next transport block (AddExpectedTb) is not erased afterwards.
    auto rxPacketBurstList = std::move(m_rxPacketBurstList);
    m_rxPacketBurstList.clear();
    std::unordered_map<uint16_t, TransportBlockInfo> transportBlocks;
    if (m_isGnb && m_isEvaluatingEndRxData)
    {
        transportBlocks = std::move(m_activeRxTransportBlocks);
        m_activeRxTransportBlocks.clear();
        m_activeRxTbArmTimes.clear();
    }
    else
    {
        transportBlocks = std::move(m_transportBlocks);
        m_transportBlocks.clear();
        m_pendingTbArmTimes.clear();
    }

    Ptr<NrGnbNetDevice> gnbRx = DynamicCast<NrGnbNetDevice>(GetDevice());
    Ptr<NrUeNetDevice> ueRx = DynamicCast<NrUeNetDevice>(GetDevice());
    std::map<uint16_t, DlHarqInfo> harqDlInfoMap;
    for (auto packetBurst : rxPacketBurstList)
    {
        for (auto packet : packetBurst->GetPackets())
        {
            if (packet->GetSize() == 0)
            {
                continue;
            }

            NrRadioBearerTag bearerTag;
            if (!packet->PeekPacketTag(bearerTag))
            {
                NS_FATAL_ERROR("No radio bearer tag found");
            }
            uint16_t rnti = bearerTag.GetRnti();

            auto itTb = transportBlocks.find(rnti);
            if (itTb == transportBlocks.end())
            {
                // Packet for other device...
                continue;
            }
            auto& tbInfo = itTb->second;

            if (!tbInfo.m_isCorrupted && !tbInfo.m_isAlreadyDecoded)
            {
                m_phyRxDataEndOkCallback(packet);
            }
            else if (tbInfo.m_isAlreadyDecoded)
            {
                NS_LOG_INFO("Suppressing duplicate delivery of already-decoded TB for RNTI "
                            << rnti << " HARQ " << +tbInfo.m_expected.m_harqProcessId);
            }
            else
            {
                NS_LOG_INFO("TB failed");
            }

            if (gnbRx)
            {
                RxPacketTraceParams traceParams(tbInfo,
                                                m_dataErrorModelEnabled,
                                                rnti,
                                                gnbRx->GetCellId(),
                                                GetBwpId(),
                                                255);
                m_rxPacketTraceGnb(traceParams);
            }
            else if (ueRx)
            {
                Ptr<NrUePhy> phy = (DynamicCast<NrUePhy>(m_phy));
                uint8_t cqi = phy->ComputeCqi(m_sinrPerceived);
                RxPacketTraceParams traceParams(tbInfo,
                                                m_dataErrorModelEnabled,
                                                rnti,
                                                ueRx->GetCellId(),
                                                GetBwpId(),
                                                cqi);
                m_rxPacketTraceUe(traceParams);

                if (m_enableDlDataPathlossTrace)
                {
                    m_dlDataPathlossTrace(GetCellId(),
                                          GetBwpId(),
                                          GetMobility()->GetObject<Node>()->GetId(),
                                          m_dlDataPathloss,
                                          cqi);
                }
            }

            // update HARQ soft-combining/decoded state once per TB, then send HARQ feedback
            // if enabled for this HARQ process
            if (!tbInfo.m_harqFeedbackSent)
            {
                tbInfo.m_harqFeedbackSent = true;
                if (!tbInfo.m_isAlreadyDecoded)
                {
                    UpdateHarqProcessStatus(rnti, tbInfo);
                }

                // Execute any deferred new-TB NDI reset armed while this burst was in-flight now
                // that this burst's HARQ status update has completed.
                const auto resetKey = std::make_tuple(tbInfo.m_expected.m_isDownlink,
                                                      rnti,
                                                      tbInfo.m_expected.m_harqProcessId);
                if (auto deferredIt = m_deferredNdiHarqResets.find(resetKey);
                    deferredIt != m_deferredNdiHarqResets.end())
                {
                    const auto deferredReset = deferredIt->second;
                    m_deferredNdiHarqResets.erase(deferredIt);
                    ResetHarqProcess(tbInfo.m_expected.m_isDownlink,
                                     rnti,
                                     tbInfo.m_expected.m_harqProcessId,
                                     deferredReset.hasNdiToggle,
                                     deferredReset.ndiToggle);
                }

                if (tbInfo.m_expected.m_harqFeedbackDisabled)
                {
                    NS_LOG_DEBUG("Skipping HARQ feedback for RNTI "
                                 << rnti << " HARQ " << +tbInfo.m_expected.m_harqProcessId
                                 << " (3GPP Rel-17 NTN HARQ feedback disabled)");
                }
                else if (tbInfo.m_expected.m_isDownlink) // DL TB
                {
                    NS_ASSERT(harqDlInfoMap.find(rnti) == harqDlInfoMap.end());
                    auto harqDlInfo = SendDlHarqFeedback(rnti, tbInfo);
                    harqDlInfoMap.insert(std::make_pair(rnti, harqDlInfo));
                }
                else
                {
                    SendUlHarqFeedback(rnti, tbInfo);
                }
            }
        }
    }
}

void
NrSpectrumPhy::EndRxData()
{
    EndRxDataInternal(false);
}

void
NrSpectrumPhy::EndRxDataInternal(bool endSignalsEarly)
{
    NS_LOG_FUNCTION(this << endSignalsEarly);
    NS_ASSERT(m_state == RX_DATA);
    struct ScopedEndRxDataGuard
    {
        bool& flag;
        ~ScopedEndRxDataGuard()
        {
            flag = false;
        }
    };
    m_isEvaluatingEndRxData = true;
    ScopedEndRxDataGuard endRxDataGuard{m_isEvaluatingEndRxData};

    m_endRxDataEvent = EventId();
    auto activeSignals = std::move(m_activeRxDataSignals);
    m_activeRxDataSignals.clear();

    bool hdFddConflict = false;
    Time hdFddRxEnd;
    if (!m_isGnb)
    {
        if (auto uePhy = DynamicCast<NrUePhy>(m_phy); uePhy && uePhy->IsHalfDuplexFdd())
        {
            hdFddRxEnd =
                endSignalsEarly ? Simulator::Now() : (m_firstRxStart + m_firstRxDuration);
            hdFddConflict = uePhy->HasHdFddUlTxConflict(m_firstRxStart, hdFddRxEnd);
        }
    }

    if (hdFddConflict)
    {
        m_interferenceData->AbortRx();
    }
    else
    {
        m_interferenceData->EndRx();
    }

    if (endSignalsEarly)
    {
        for (const auto& sig : activeSignals)
        {
            m_interferenceData->EndSignalMimoEarly(sig.params);
            if (m_interferenceSrs)
            {
                m_interferenceSrs->EndSignalMimoEarly(sig.params);
            }
        }
    }

    if (hdFddConflict)
    {
        NS_LOG_DEBUG("HD-FDD UE aborting DL DATA reception ["
                     << m_firstRxStart.As(Time::US) << ", " << hdFddRxEnd.As(Time::US)
                     << "] due to overlapping UL TX or switching guard violation");
        m_rxPacketBurstList.clear();
        m_rxControlMessageList.clear();
        m_transportBlocks.clear();
        m_pendingTbArmTimes.clear();
        m_mimoSinrPerceived.clear();
        if (!m_deferredNdiHarqResets.empty())
        {
            auto deferredResets = std::move(m_deferredNdiHarqResets);
            m_deferredNdiHarqResets.clear();
            for (const auto& [key, deferredReset] : deferredResets)
            {
                const auto& [isDl, resetRnti, resetPid] = key;
                ResetHarqProcess(isDl,
                                 resetRnti,
                                 resetPid,
                                 deferredReset.hasNdiToggle,
                                 deferredReset.ndiToggle);
            }
        }
        if (m_unlicensedMode)
        {
            MaybeCcaBusy();
        }
        else
        {
            ChangeState(IDLE, Seconds(0));
        }
        return;
    }

    // check if transport blocks are corrupted
    CheckTransportBlockCorruptionStatus();

    auto rxControlMessageList = std::move(m_rxControlMessageList);
    m_rxControlMessageList.clear();

    // trace packet bursts, then receive non-corrupted and send harq feedback
    ProcessReceivedPacketBurst();

    // Flush any remaining deferred new-TB NDI HARQ resets (e.g., empty-burst completion or when
    // the newly armed burst never arrives).
    if (!m_deferredNdiHarqResets.empty())
    {
        auto deferredResets = std::move(m_deferredNdiHarqResets);
        m_deferredNdiHarqResets.clear();
        for (const auto& [key, deferredReset] : deferredResets)
        {
            const auto& [isDl, resetRnti, resetPid] = key;
            ResetHarqProcess(isDl,
                             resetRnti,
                             resetPid,
                             deferredReset.hasNdiToggle,
                             deferredReset.ndiToggle);
        }
    }

    // forward control messages of this frame to NrPhy
    if (!rxControlMessageList.empty() && m_phyRxCtrlEndOkCallback)
    {
        m_phyRxCtrlEndOkCallback(rxControlMessageList, GetBwpId());
    }

    // if in unlicensed mode check after reception if the state should be
    // changed to IDLE or CCA_BUSY
    if (m_unlicensedMode)
    {
        MaybeCcaBusy();
    }
    else
    {
        ChangeState(IDLE, Seconds(0));
    }
}

void
NrSpectrumPhy::EndRxCtrl()
{
    EndRxCtrlInternal(false);
}

void
NrSpectrumPhy::EndRxCtrlInternal(bool endSignalsEarly)
{
    NS_LOG_FUNCTION(this << endSignalsEarly);
    NS_ASSERT(m_state == RX_DL_CTRL || m_state == RX_UL_CTRL);
    m_endRxCtrlEvent = EventId();
    auto activeSignals = std::move(m_activeRxCtrlSignals);
    m_activeRxCtrlSignals.clear();
    const bool wasDlCtrl = (m_state == RX_DL_CTRL);

    bool hdFddConflict = false;
    Time hdFddRxEnd;
    if (wasDlCtrl && !m_isGnb)
    {
        if (auto uePhy = DynamicCast<NrUePhy>(m_phy); uePhy && uePhy->IsHalfDuplexFdd())
        {
            hdFddRxEnd =
                endSignalsEarly ? Simulator::Now() : (m_firstRxStart + m_firstRxDuration);
            hdFddConflict = uePhy->HasHdFddUlTxConflict(m_firstRxStart, hdFddRxEnd);
        }
    }

    if (hdFddConflict)
    {
        m_interferenceCtrl->AbortRx();
    }
    else
    {
        m_interferenceCtrl->EndRx();
    }

    if (endSignalsEarly)
    {
        if (wasDlCtrl)
        {
            m_ctrlEndTime = Simulator::Now();
        }
        for (const auto& sig : activeSignals)
        {
            m_interferenceData->EndSignalMimoEarly(sig);
            if (wasDlCtrl)
            {
                m_interferenceCtrl->EndSignalMimoEarly(sig);
            }
            if (m_interferenceSrs)
            {
                m_interferenceSrs->EndSignalMimoEarly(sig);
            }
        }
    }

    auto rxControlMessageList = std::move(m_rxControlMessageList);
    m_rxControlMessageList.clear();

    if (hdFddConflict)
    {
        NS_LOG_DEBUG("HD-FDD UE aborting DL CTRL reception ["
                     << m_firstRxStart.As(Time::US) << ", " << hdFddRxEnd.As(Time::US)
                     << "] due to overlapping UL TX or switching guard violation");
        if (m_unlicensedMode)
        {
            MaybeCcaBusy();
        }
        else
        {
            ChangeState(IDLE, Seconds(0));
        }
        return;
    }

    // control error model not supported
    // forward control messages of this frame to NrPhy
    if (!rxControlMessageList.empty())
    {
        if (m_phyRxCtrlEndOkCallback)
        {
            m_phyRxCtrlEndOkCallback(rxControlMessageList, GetNrPhy()->DoGetArfcn());
        }
    }

    // if in unlicensed mode check after reception if we are in IDLE or CCA_BUSY mode
    if (m_unlicensedMode)
    {
        MaybeCcaBusy();
    }
    else
    {
        ChangeState(IDLE, Seconds(0));
    }
}

void
NrSpectrumPhy::EndRxSrs()
{
    EndRxSrsInternal(false);
}

void
NrSpectrumPhy::EndRxSrsInternal(bool endSignalsEarly)
{
    NS_LOG_FUNCTION(this << endSignalsEarly);
    NS_ASSERT(m_state == RX_UL_SRS && m_rxControlMessageList.size() == 1);
    m_endRxSrsEvent = EventId();
    auto activeSignals = std::move(m_activeRxSrsSignals);
    m_activeRxSrsSignals.clear();

    // notify interference calculator that the reception of SRS is finished,
    // so that chunk processors can be notified to calculate SINR, and if other
    // processor is registered
    m_interferenceSrs->EndRx();

    if (endSignalsEarly)
    {
        for (const auto& sig : activeSignals)
        {
            m_interferenceData->EndSignalMimoEarly(sig);
            m_interferenceSrs->EndSignalMimoEarly(sig);
        }
    }

    auto rxControlMessageList = std::move(m_rxControlMessageList);
    m_rxControlMessageList.clear();

    if (m_phyRxCtrlEndOkCallback)
    {
        m_phyRxCtrlEndOkCallback(rxControlMessageList, GetBwpId());
    }

    // if in unlicensed mode check after reception if we are in IDLE or CCA_BUSY mode
    if (m_unlicensedMode)
    {
        MaybeCcaBusy();
    }
    else
    {
        ChangeState(IDLE, Seconds(0));
    }
}

void
NrSpectrumPhy::MaybeCcaBusy()
{
    NS_LOG_FUNCTION(this);
    Time delayUntilCcaEnd = m_interferenceData->GetEnergyDuration(m_ccaMode1ThresholdW);
    if (!delayUntilCcaEnd.IsZero())
    {
        NS_LOG_DEBUG("Channel detected BUSY for:" << delayUntilCcaEnd << " ns.");

        ChangeState(CCA_BUSY, delayUntilCcaEnd);

        // check if with the new energy the channel will be for longer time in CCA_BUSY
        if (m_busyTimeEnds < Simulator::Now() + delayUntilCcaEnd)
        {
            m_busyTimeEnds = Simulator::Now() + delayUntilCcaEnd;

            if (m_checkIfIsIdleEvent.IsPending())
            {
                m_checkIfIsIdleEvent.Cancel();
            }

            NS_LOG_DEBUG("Check if still BUSY in:" << delayUntilCcaEnd
                                                   << " us, and that is at "
                                                      " time:"
                                                   << Simulator::Now() + delayUntilCcaEnd
                                                   << " and current time is:" << Simulator::Now());

            m_checkIfIsIdleEvent =
                Simulator::Schedule(delayUntilCcaEnd, &NrSpectrumPhy::CheckIfStillBusy, this);
        }
    }
    else
    {
        NS_ABORT_MSG_IF(m_checkIfIsIdleEvent.IsPending(),
                        "Unexpected state: returning to IDLE while there is an event "
                        "running that should switch from CCA_BUSY to IDLE ?!");
        NS_LOG_DEBUG("Channel detected IDLE after being in: " << m_state << " state.");
        ChangeState(IDLE, Seconds(0));
    }
}

void
NrSpectrumPhy::CheckIfStillBusy()
{
    NS_LOG_FUNCTION(this);
    NS_ABORT_MSG_IF(m_state == IDLE, "This function should not be called when in IDLE state.");
    // If in state of RX/TX do not switch to CCA_BUSY until RX/TX is finished.
    // When RX/TX finishes, check if the channel is still busy.
    if (m_state == CCA_BUSY)
    {
        MaybeCcaBusy();
    }
    else // RX_DL_CTRL, RX_UL_CTRL, RX_DATA, TX
    {
        Time delayUntilCcaEnd = m_interferenceData->GetEnergyDuration(m_ccaMode1ThresholdW);

        if (delayUntilCcaEnd.IsZero())
        {
            NS_LOG_INFO(" Channel found IDLE as expected.");
        }
        else
        {
            NS_LOG_INFO(" Wait while channel BUSY for: " << delayUntilCcaEnd << " ns.");
        }
    }
}

bool
NrSpectrumPhy::IsOnlySrs(const std::list<Ptr<NrControlMessage>>& ctrlMsgList)
{
    NS_ASSERT_MSG(!ctrlMsgList.empty(), "Passed an empty uplink control list");

    return ctrlMsgList.size() == 1 &&
           (*ctrlMsgList.begin())->GetMessageType() == NrControlMessage::SRS;
}

void
NrSpectrumPhy::ReportWbDlDataSnrPerceived(const double dlDataSnr)
{
    NS_LOG_FUNCTION(this << dlDataSnr);

    Ptr<NrUeNetDevice> ueNetDevice = DynamicCast<NrUeNetDevice>(GetDevice());

    m_dlDataSnrTrace(m_phy->GetCurrentSfnSf(),
                     m_phy->GetCellId(),
                     m_phy->GetBwpId(),
                     ueNetDevice->GetImsi(),
                     dlDataSnr);
}

int64_t
NrSpectrumPhy::AssignStreams(int64_t stream)
{
    NS_LOG_FUNCTION(this << stream);
    m_random->SetStream(stream);
    return 1;
}

void
NrSpectrumPhy::UpdateMimoSinrPerceived(const std::vector<MimoSinrChunk>& mimoChunks)
{
    m_mimoSinrPerceived = mimoChunks;
}

void
NrSpectrumPhy::AddDataMimoChunkProcessor(const Ptr<NrMimoChunkProcessor>& p)
{
    NS_LOG_FUNCTION(this);
    m_interferenceData->AddMimoChunkProcessor(p);
}

void
NrSpectrumPhy::AddCsiRsMimoChunkProcessor(const Ptr<NrMimoChunkProcessor>& p)
{
    NS_LOG_FUNCTION(this);
    m_interferenceCsiRs->AddMimoChunkProcessor(p);
}

void
NrSpectrumPhy::AddCsiImMimoChunkProcessor(const Ptr<NrMimoChunkProcessor>& p)
{
    NS_LOG_FUNCTION(this);
    m_interferenceCsiIm->AddMimoChunkProcessor(p);
}

void
NrSpectrumPhy::StartRxCsiRs(const Ptr<NrSpectrumSignalParametersCsiRs>& csiRsParams)
{
    // TODO extend in future to support a predefined set of beams
    // A UE without an RNTI (not connected yet) is not the target of any CSI-RS
    if (m_rnti != 0 && csiRsParams->rnti == m_rnti)
    {
        const Time rxStart = Simulator::Now();
        const Time rxEnd = rxStart + csiRsParams->duration;
        if (!m_isGnb)
        {
            if (auto uePhy = DynamicCast<NrUePhy>(m_phy); uePhy && uePhy->IsHalfDuplexFdd())
            {
                if (uePhy->HasHdFddUlTxConflict(rxStart, rxEnd))
                {
                    NS_LOG_DEBUG("HD-FDD UE RF switch in UL TX/guard; ignoring overlapping "
                                 "CSI-RS signal");
                    return;
                }
            }
        }
        if (m_endRxCsiRsEvent.IsPending())
        {
            Simulator::Cancel(m_endRxCsiRsEvent);
            m_interferenceCsiRs->AbortRx();
            if (m_activeCsiRsSignal)
            {
                m_interferenceCsiRs->EndSignalMimoEarly(m_activeCsiRsSignal);
            }
        }
        if (m_checkCsiImEvent.IsPending())
        {
            Simulator::Cancel(m_checkCsiImEvent);
        }
        m_activeCsiRsSignal = csiRsParams;
        // add this signal to all the signals
        m_interferenceCsiRs->AddSignalMimo(csiRsParams, csiRsParams->duration);
        // declare the start of the reception of the CSI-RS signal
        m_interferenceCsiRs->StartRxMimo(csiRsParams);
        // declare the end of the reception of the CSI-RS signal (or abort on HD-FDD conflict)
        m_endRxCsiRsEvent = Simulator::Schedule(csiRsParams->duration,
                                                &NrSpectrumPhy::EndRxCsiRs,
                                                this,
                                                rxStart,
                                                rxEnd);

        // Check after the DL control, which tells whether the UE is scheduled in
        // this slot; with a propagation delay, the CSI-RS sent at the end of the
        // DL control arrives after the control ended on the UE timeline
        m_checkCsiImEvent = Simulator::Schedule(
            std::max(m_ctrlEndTime - Simulator::Now(), Time(0)) + NanoSeconds(2),
            &NrSpectrumPhy::CheckIfCsiImNeeded,
            this,
            csiRsParams,
            rxStart,
            rxEnd);
    }
}

void
NrSpectrumPhy::EndRxCsiRs(Time rxStart, Time rxEnd)
{
    NS_LOG_FUNCTION(this << rxStart << rxEnd);
    m_endRxCsiRsEvent = EventId();
    m_activeCsiRsSignal = nullptr;

    if (!m_isGnb)
    {
        if (auto uePhy = DynamicCast<NrUePhy>(m_phy); uePhy && uePhy->IsHalfDuplexFdd())
        {
            if (uePhy->HasHdFddUlTxConflict(rxStart, rxEnd))
            {
                NS_LOG_DEBUG("HD-FDD UE aborting CSI-RS reception ["
                             << rxStart.As(Time::US) << ", " << rxEnd.As(Time::US)
                             << "] due to overlapping UL TX or switching guard violation");
                if (m_checkCsiImEvent.IsPending())
                {
                    Simulator::Cancel(m_checkCsiImEvent);
                }
                m_checkCsiImEvent = EventId();
                if (m_interferenceCsiRs)
                {
                    m_interferenceCsiRs->AbortRx();
                }
                return;
            }
        }
    }

    if (m_interferenceCsiRs)
    {
        m_interferenceCsiRs->EndRx();
    }
}

void
NrSpectrumPhy::CheckIfCsiImNeeded(const Ptr<NrSpectrumSignalParametersCsiRs>& csiRsParams,
                                  Time csiRsStart,
                                  Time csiRsEnd)
{
    NS_LOG_FUNCTION(this << csiRsStart << csiRsEnd);
    m_checkCsiImEvent = EventId();

    // The UE may have changed its bandwidth, and so its spectrum model, since it received
    // the CSI-RS, for example when it connects to a cell; that CSI-RS is then stale
    if (csiRsParams->psd->GetSpectrumModel() != m_rxSpectrumModel)
    {
        NS_LOG_DEBUG("Ignoring a CSI-RS received before a bandwidth change");
        return;
    }

    if (!m_phy || !m_hasRnti || m_rnti == 0 || csiRsParams->rnti != m_rnti ||
        csiRsParams->cellId != GetCellId())
    {
        NS_LOG_DEBUG("Ignoring a stale CSI-RS after cell or RNTI reset");
        return;
    }

    Ptr<NrUePhy> nrUePhy = DynamicCast<NrUePhy>(m_phy);
    if (!nrUePhy)
    {
        return;
    }
    if (!m_isGnb && nrUePhy->IsHalfDuplexFdd() &&
        nrUePhy->HasHdFddUlTxConflict(csiRsStart, csiRsEnd))
    {
        NS_LOG_DEBUG("HD-FDD UE suppressing CSI-RS CQI/CSI-IM for ["
                     << csiRsStart.As(Time::US) << ", " << csiRsEnd.As(Time::US)
                     << "] due to overlapping UL TX or switching guard violation");
        return;
    }

    bool pdschCsiEnabled = nrUePhy->GetCsiFeedbackType() & CsiFeedbackFlag::CQI_PDSCH_MIMO;

    // CSI-IM enabled
    if (m_interferenceCsiIm->IsChunkProcessorSet())
    {
        // Schedule only CSI-IM if either PDSCH is disabled, or it is enabled but the UE is not
        // scheduled in this slot
        if ((!pdschCsiEnabled) || (pdschCsiEnabled && !IsUeScheduled()))
        {
            ScheduleCsiIm(csiRsParams);
        }
    }
    else // CSI-IM not enabled
    {
        // if CSI-IM and PDSCH are both disable, generate CSI based on CSI-RS
        if (!pdschCsiEnabled)
        {
            nrUePhy->GenerateCsiRsCqi();
        }
        // else CSI will be generated once PDSCH is being received
    }
}

void
NrSpectrumPhy::ScheduleCsiIm(Ptr<SpectrumSignalParameters> csiRsParams)
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT(m_interferenceCsiIm);
    Ptr<NrUePhy> uePhy = DynamicCast<NrUePhy>(m_phy);
    NS_ASSERT(uePhy);
    const Time csiImDuration = m_phy->GetSymbolPeriod() * uePhy->GetCsiImDuration();
    const Time rxStart = Simulator::Now();
    const Time rxEnd = rxStart + csiImDuration;
    if (!m_isGnb && uePhy->IsHalfDuplexFdd() && uePhy->HasHdFddUlTxConflict(rxStart, rxEnd))
    {
        NS_LOG_DEBUG("HD-FDD UE RF switch in UL TX/guard; skipping overlapping CSI-IM measurement");
        return;
    }
    if (m_endRxCsiImEvent.IsPending())
    {
        Simulator::Cancel(m_endRxCsiImEvent);
        m_interferenceCsiIm->AbortRx();
        if (m_activeCsiImSignal)
        {
            m_interferenceCsiIm->EndSignalMimoEarly(m_activeCsiImSignal);
        }
    }
    // add fake signal to trigger NrInterference calculation for the duration of the fake CSI-IM
    // signal, simulating device wake-up triggered by CSI-RS for interference measurement of channel
    Ptr<SpectrumSignalParameters> fakeCsiImSignal = Create<SpectrumSignalParameters>();
    fakeCsiImSignal->duration = csiImDuration;
    fakeCsiImSignal->psd = csiRsParams->psd;
    fakeCsiImSignal->spectrumChannelMatrix = csiRsParams->spectrumChannelMatrix;
    m_activeCsiImSignal = fakeCsiImSignal;
    m_interferenceCsiIm->AddSignalMimo(fakeCsiImSignal, fakeCsiImSignal->duration);
    m_interferenceCsiIm->StartRxMimo(fakeCsiImSignal);
    // schedule CSI-IM completion to pass interference to callbacks (or abort on HD-FDD conflict)
    m_endRxCsiImEvent = Simulator::Schedule(fakeCsiImSignal->duration,
                                            &NrSpectrumPhy::EndRxCsiIm,
                                            this,
                                            rxStart,
                                            rxEnd);
}

void
NrSpectrumPhy::EndRxCsiIm(Time rxStart, Time rxEnd)
{
    NS_LOG_FUNCTION(this << rxStart << rxEnd);
    m_endRxCsiImEvent = EventId();
    m_activeCsiImSignal = nullptr;

    if (!m_isGnb)
    {
        if (auto uePhy = DynamicCast<NrUePhy>(m_phy); uePhy && uePhy->IsHalfDuplexFdd())
        {
            if (uePhy->HasHdFddUlTxConflict(rxStart, rxEnd))
            {
                NS_LOG_DEBUG("HD-FDD UE aborting CSI-IM measurement ["
                             << rxStart.As(Time::US) << ", " << rxEnd.As(Time::US)
                             << "] due to overlapping UL TX or switching guard violation");
                if (m_interferenceCsiIm)
                {
                    m_interferenceCsiIm->AbortRx();
                }
                return;
            }
        }
    }

    if (m_interferenceCsiIm)
    {
        m_interferenceCsiIm->EndRx();
    }
}

bool
NrSpectrumPhy::IsUeScheduled() const
{
    return m_transportBlocks.contains(m_rnti);
}

void
NrSpectrumPhy::AddExpectedDlCtrlEnd(Time ctrlEndTime)
{
    m_ctrlEndTime = ctrlEndTime;
}

} // namespace ns3
