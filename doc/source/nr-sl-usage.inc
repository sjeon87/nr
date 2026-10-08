.. Copyright (c) 2022 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
..
.. SPDX-License-Identifier: GPL-2.0-only

.. _NrSlUsage:

NR sidelink usage
=================

This section describes how to configure an NR sidelink simulation and lists the
sidelink attributes.  The sidelink example programs are described in
:ref:`NrSlExamples`.  The design of the sidelink model, and its
scope and limitations, are described in the :doc:`NR sidelink <sidelink>`
chapter.

Getting started
###############

Sidelink support is not built by default.  It is enabled with the CMake
option ``NR_SIDELINK``, which requires SQLite (the ns-3 option ``NS3_SQLITE``
must remain enabled and the SQLite development package must be installed):

.. sourcecode:: bash

    $ ./ns3 configure --enable-examples --enable-tests -- -DNR_SIDELINK=ON
    $ ./ns3 build
    $ ./ns3 run cttc-nr-v2x-demo-simple

The steps of a sidelink simulation are described below using the simplest
example, ``cttc-nr-v2x-demo-simple.cc``, in which one UE sends groupcast
traffic to another UE 20 m away, out of network coverage.

**Spectrum and channel.**  The sidelink carrier is created in the same way as
a Uu carrier, with one operation band containing one component carrier and
one bandwidth part.  The sidelink is intended to be used without a
fast-fading channel model (see Sidelink scope and limitations), so the
channels are assigned with ``INIT_PROPAGATION`` only:

.. sourcecode:: cpp

    CcBwpCreator ccBwpCreator;
    CcBwpCreator::SimpleOperationBandConf bandConfSl(centralFrequencyBandSl,
                                                     bandwidthBandSl,
                                                     1);
    OperationBandInfo bandSl = ccBwpCreator.CreateOperationBandContiguousCc(bandConfSl);

    Ptr<NrChannelHelper> channelHelper = CreateObject<NrChannelHelper>();
    channelHelper->ConfigureFactories("V2V-Highway", "Default", "ThreeGpp");
    channelHelper->AssignChannelsToBands({bandSl}, NrChannelHelper::INIT_PROPAGATION);
    BandwidthPartInfoPtrVector allBwps = CcBwpCreator::GetAllBwps({bandSl});

**Helper and attributes.**  An ``NrSlHelper`` creates and connects the
sidelink stack.  Attributes of the sidelink (PC5) PHY and MAC, the sidelink
scheduler and the sidelink error model (see Sidelink error models) are set
through the helper before the devices are installed:

.. sourcecode:: cpp

    auto nrHelper = CreateObject<NrSlHelper>();
    nrHelper->SetPc5PhyAttribute("TxPower", DoubleValue(txPower));
    nrHelper->SetPc5MacAttribute("EnableSensing", BooleanValue(false));
    nrHelper->SetPc5MacAttribute("T1", UintegerValue(2));
    nrHelper->SetPc5MacAttribute("T2", UintegerValue(33));
    nrHelper->SetSlErrorModelTypeId(NrSlStaticErrorModel::GetTypeId());
    nrHelper->SetSlSchedulerTypeId(NrSlUeMacSchedulerDefault::GetTypeId());
    nrHelper->SetSlSchedulerAttribute("DefaultMcs", UintegerValue(14));

**Preconfiguration.**  Out of coverage, the UEs take their sidelink
configuration from the preconfiguration, a
``NrSlRrcSap::SidelinkPreconfigNr`` structure that follows the
``SL-PreconfigurationNR`` IE of TS 38.331: the sidelink bandwidth part, its
resource pool, the TDD pattern and the UE-selected parameters.  An
``NrSlPreconfigurationFactory`` builds it from attributes, whose defaults are
valid values; the example changes the numerology, the TDD pattern, the
sidelink bitmap and the subchannel size:

.. sourcecode:: cpp

    auto slPreconfig = CreateObject<NrSlPreconfigurationFactory>();
    slPreconfig->SetAttribute("Numerology", UintegerValue(numerologyBwpSl));
    slPreconfig->SetAttribute("TddPattern", StringValue("DL|DL|DL|F|UL|UL|UL|UL|UL|UL|"));
    slPreconfig->SetAttribute("TimeResource", StringValue("111111000111"));
    slPreconfig->SetAttribute("SubchannelSize", UintegerValue(50));

**Device installation.**  One call installs the UE devices, connects their
sidelink stack and gives them the preconfiguration, which the factory
creates for the sidelink bandwidth part (its center frequency and
bandwidth are taken from the bandwidth part):

.. sourcecode:: cpp

    NetDeviceContainer ueNetDev =
        nrHelper->InstallPc5UeDevice(ueNodes, allBwps, slPreconfig->Create(*allBwps.at(0).get()));

**Bearers and traffic.**  After the IP stack is installed and addresses are
assigned, a sidelink radio bearer is activated for each traffic flow.  The
flow is described by a ``SidelinkInfo`` structure, which sets the cast type,
the destination Layer-2 ID and the traffic profile used by the scheduler
(for example, dynamic or SPS scheduling, the resource reservation interval,
the packet delay budget, the priority, and whether HARQ is enabled).  An
``NrSlQosRule`` maps the IP packets of the flow to the bearer:

.. sourcecode:: cpp

    SidelinkInfo slInfo;
    slInfo.m_castType = SidelinkInfo::CastType::Groupcast;
    slInfo.m_dstL2Id = 255;
    slInfo.m_rri = MilliSeconds(100);
    slInfo.m_pdb = delayBudget;
    slInfo.m_harqEnabled = harqEnabled;
    Ptr<NrSlQosRule> rule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::BIDIRECTIONAL, groupAddress4, slInfo);
    nrHelper->ActivateNrSlBearer(slBearersActivationTime, ueNetDev, rule);

Any ns-3 application can then generate the traffic; the example uses an
``OnOffHelper`` sending to the multicast address on the transmitting UE and
a ``PacketSinkHelper`` on the receiving UE.  The applications should start
after the bearers are activated.

Configuring the sidelink
########################

The sidelink configuration of a UE has two parts, set in different places:

* **The preconfiguration** describes the sidelink carrier as a UE out of
  coverage learns it: the sidelink bandwidth part (numerology, symbols,
  bandwidth), its resource pools, the TDD pattern, and the UE-selected
  parameters such as the maximum number of PSSCH transmissions of a TB.  It
  is the ``NrSlRrcSap::SidelinkPreconfigNr`` structure, which follows the
  ``SL-PreconfigurationNR`` IE of TS 38.331, and it is applied to a UE only
  by the UE RRC (``NrSlUeRrc::SetNrSlPreconfiguration()``), which configures
  the sidelink PHY and MAC from it.  The helper does not build or change it.
* **Object attributes** configure the behaviour of the sidelink objects that
  TS 38.331 does not configure, such as the transmit power, the sensing and
  selection window parameters of the MAC, the scheduler and the error model.
  They are set on the helper, which applies them to the UEs that it installs
  afterwards.

**The preconfiguration factory.**  ``NrSlPreconfigurationFactory`` builds a
preconfiguration with one sidelink bandwidth part and one resource pool (pool
ID 0).  Its attributes are named after the TS 38.331 fields, take plain
values (milliseconds, slots, RBs, dBm) instead of the encoded enumerations of
``NrSlRrcSap``, and have valid defaults (see the table in Attributes).
``Create()`` checks each value against the legal values of TS 38.331 and the
assumptions of the model, and aborts with a message that names the attribute.
It takes the center frequency and bandwidth in Hz, either directly or from a
bandwidth part:

.. sourcecode:: cpp

    auto slPreconfig = CreateObject<NrSlPreconfigurationFactory>();
    slPreconfig->SetAttribute("TimeResource", StringValue("111111000111"));
    slPreconfig->SetAttribute("ResourceReservePeriodList", StringValue("0,20,50,100"));
    slPreconfig->SetAttribute("PsfchPeriod", UintegerValue(4));
    NrSlRrcSap::SidelinkPreconfigNr preconfig = slPreconfig->Create(*allBwps.at(0).get());

The ``ThresRsrp`` attribute sets all 64 entries of ``sl-Thres-RSRP-List``
alike; ``SetThresRsrpList()`` sets the entries individually.  The returned
structure can be edited before it is installed.  A second pool, for example,
is created with ``CreatePool()``, which uses the current pool attributes, and
is added to the bandwidth part:

.. sourcecode:: cpp

    slPreconfig->SetAttribute("SubchannelSize", UintegerValue(25));
    NrSlRrcSap::SlResourcePoolConfigNr poolConfig;
    poolConfig.haveSlResourcePoolConfigNr = true;
    poolConfig.slResourcePoolId.id = 1;
    poolConfig.slResourcePool = slPreconfig->CreatePool();
    auto& slBwp = preconfig.slPreconfigFreqInfoList[0].slBwpList[0];
    slBwp.slBwpPoolConfigCommonNr.slTxPoolSelectedNormal[1] = poolConfig;

The fields that are not standard (``slCenterFrequency``, which stands in for
the point A of the carrier, and the TDD pattern of ``SlPreconfigGeneralNr``)
are described in Sidelink RRC.

**Installing the UEs.**  Each install call returns UEs that are ready for
sidelink: the devices are installed, their sidelink stack is connected, and
the preconfiguration is applied.  There are three forms:

* ``InstallPc5UeDevice(nodes, allBwps, preconfig)`` installs sidelink on all
  the bandwidth parts of ``allBwps``, which come from ``CcBwpCreator`` as for
  Uu.  The sidelink bandwidth part is the one whose center frequency matches
  that of the preconfiguration.
* ``InstallPc5UeDevice(nodes, channel, centerFrequencyHz, bandwidthHz,
  factory)`` is a shortcut for one carrier with one bandwidth part: it builds
  the bandwidth part on the given channel, and the preconfiguration from the
  factory (or from the factory defaults if ``factory`` is ``nullptr``).
* ``InstallUuPc5UeDevice(nodes, allBwps, pc5BwpIds, preconfig)`` installs
  sidelink only on the bandwidth parts whose indices are in ``pc5BwpIds`` and
  Uu (``NrUeMac``, ``NrUePhy``, ``NrSpectrumPhy``) on the others, for
  example for a UE-to-Network relay.  The PC5 and Uu objects are configured
  separately, with ``SetPc5...Attribute()`` and ``SetUu...Attribute()``.

Groups of UEs that must use the same pool, such as relay UEs and the
sidelink-only remote UEs that they serve, are installed with the same
preconfiguration:

.. sourcecode:: cpp

    // allBwps holds the Uu and the sidelink bandwidth parts, slBwp only the
    // sidelink one
    auto preconfig = slPreconfig->Create(*band.GetBwpAt(0, bwpIdSl));
    NetDeviceContainer relayDevs =
        nrSlHelper->InstallUuPc5UeDevice(relayNodes, allBwps, {bwpIdSl}, preconfig);
    NetDeviceContainer remoteDevs =
        nrSlHelper->InstallPc5UeDevice(remoteNodes, slBwp, preconfig);

**Helper settings.**  The ``Set...()`` methods of the helper apply to the UEs
installed after the call, as with ``NrHelper``:

* ``SetPc5MacAttribute()``, ``SetPc5PhyAttribute()`` and
  ``SetPc5SpectrumAttribute()`` configure ``NrSlUeMac``, ``NrSlUePhy`` and
  ``NrSlSpectrumPhy``; ``SetUuMacAttribute()``, ``SetUuPhyAttribute()`` and
  ``SetUuSpectrumAttribute()`` configure the Uu bandwidth parts of
  ``InstallUuPc5UeDevice()``.  The ``NrHelper`` methods that set the UE MAC,
  PHY and spectrum types and attributes are not available on
  ``NrSlHelper``, nor is ``InstallUeDevice()``.
* ``SetSlSchedulerTypeId()`` and ``SetSlSchedulerAttribute()`` select and
  configure the sidelink scheduler (``NrSlUeMacSchedulerDefault`` by
  default).
* ``SetSlMcsControllerTypeId()`` and ``SetSlMcsControllerAttribute()``
  attach an MCS controller to the scheduler (see Adaptive MCS control).
* ``SetSlErrorModelTypeId()`` and ``SetSlErrorModelAttribute()`` select and
  configure the sidelink error model.

The constructor of ``NrSlHelper`` sets the UE antenna to one isotropic
element, since the sidelink model does not use beamforming.

**Reaching the installed objects.**  A sidelink UE has one sidelink bandwidth
part.  The static methods ``GetPc5Mac()``, ``GetPc5Phy()``,
``GetSlScheduler()`` and ``GetSlMcsController()`` return its objects, for
example to connect a trace or to change an attribute after installation:

.. sourcecode:: cpp

    NrSlHelper::GetPc5Mac(ueNetDev.Get(0))
        ->TraceConnectWithoutContext("SlPscchScheduling", MakeCallback(&NotifyPscch));

Migrating from the NR V2X extension
###################################

The NR V2X extension (the ``v2x-1.1`` tag of the 5G-LENA repository)
configured the sidelink differently.  The changes to
``cttc-nr-v2x-demo-simple.cc`` and ``nr-v2x-west-to-east-highway.cc`` show
the correspondence:

* **Helpers.**  The V2X examples used an ``NrHelper`` to install the devices
  and a separate ``NrSlHelper`` to prepare them.  ``NrSlHelper`` is now a
  subclass of ``NrHelper`` and one object does both; the EPC helper is set
  on it with ``SetEpcHelper()`` as before.
* **Device types.**  ``SetUeMacTypeId(NrSlUeMac::GetTypeId())`` and
  ``SetBwpManagerTypeId(NrSlBwpManagerUe)`` are gone: the install calls of
  ``NrSlHelper`` install the sidelink types.  ``SetUeMacAttribute()`` and
  ``SetUePhyAttribute()`` for the sidelink MAC and PHY become
  ``SetPc5MacAttribute()`` and ``SetPc5PhyAttribute()``.
* **Scheduler and MCS.**  ``NrSlUeMacSchedulerFixedMcs`` with its ``Mcs``
  attribute became ``NrSlUeMacSchedulerDefault`` with ``DefaultMcs``, set
  with ``SetSlSchedulerTypeId()`` and ``SetSlSchedulerAttribute()``.
* **Error model.**  ``SetSlErrorModel("ns3::NrEesmIrT1")`` and
  ``SetUeSlAmcAttribute("AmcModel", ...)`` became
  ``SetSlErrorModelTypeId(NrSlStaticErrorModel::GetTypeId())``; the sidelink
  error models are described in Sidelink error models.
* **Installation and preconfiguration.**  ``InstallUeDevice()``, then
  ``PrepareUeForSidelink(devices, bwpIds)``, then about 100 lines that built
  the pool with ``NrSlCommResourcePoolFactory`` and the
  ``LteRrcSap`` preconfiguration structures field by field, then
  ``InstallNrSlPreConfiguration()``, became one
  ``NrSlPreconfigurationFactory`` with the values that the examples change,
  and one ``InstallPc5UeDevice()`` call.  The structures are now in
  ``NrSlRrcSap``.  The bitmap of the highway example, given on the command
  line as ``"1|1|1|1|1|1|0|0|0|1|1|1"``, is now ``"111111000111"``.
* **Bandwidth.**  ``bandwidthBandSl`` was given in multiples of 100 kHz (400
  for 40 MHz) and passed to ``SimpleOperationBandConf``, which takes Hz, so
  the operation band was 400 Hz wide; the preconfiguration, built separately,
  said 40 MHz.  The examples now give the bandwidth in Hz (``40e6``), and the
  UE RRC aborts if the bandwidth of the preconfiguration differs from that of
  the bandwidth part.
* **Bearers.**  ``LteSlTft`` became ``NrSlQosRule``, and the traffic profile is
  passed in a ``SidelinkInfo`` structure.

Attributes
##########

The following tables list the attributes of the sidelink classes, with their
default values.  Attributes inherited from the Uu classes, and pointer
attributes that the helper sets, are not listed.  The output of
``--PrintAttributes=ns3::<class>`` gives the full help text of each attribute.

.. list-table:: ``NrSlPreconfigurationFactory``
   :header-rows: 1
   :widths: 22 14 24 40

   * - Attribute
     - Default
     - Legal values
     - Description
   * - ``Numerology``
     - 0
     - 0-3
     - Numerology of the sidelink bandwidth part (``SL-BWP-Generic``)
   * - ``LengthSymbols``
     - 14
     - 7-14
     - Sidelink symbols in a slot (``sl-LengthSymbols``)
   * - ``StartSymbol``
     - 0
     - 0-7
     - First sidelink symbol of a slot (``sl-StartSymbol``)
   * - ``TddPattern``
     - ``UL|UL|...`` (10 UL slots)
     - as ``NrGnbPhy::Pattern``
     - TDD pattern of the carrier; sidelink uses its UL slots (``sl-TDD-Configuration``)
   * - ``TimeResource``
     - ``1111111111``
     - 0 and 1; length a multiple of the UL slots and at least the pattern length
     - Sidelink bitmap over the UL slots (``sl-TimeResource``)
   * - ``SubchannelSize``
     - 10
     - 10, 15, 20, 25, 50, 75, 100
     - Subchannel size in RBs (``sl-SubchannelSize``)
   * - ``PscchSymbols``
     - 1
     - 1, 2, 3 (1 is not a 3GPP value)
     - PSCCH symbols (``sl-TimeResourcePSCCH``)
   * - ``PscchRbs``
     - 10
     - 10, 12, 15, 20, 25; at most ``SubchannelSize``
     - PSCCH RBs (``sl-FreqResourcePSCCH``)
   * - ``SensingWindow``
     - 100 ms
     - 100 ms, 1100 ms
     - Sensing window (``sl-SensingWindow``)
   * - ``SelectionWindow``
     - 5
     - 1, 5, 10, 20
     - Selection window in slots before numerology scaling (``sl-SelectionWindowList``)
   * - ``ResourceReservePeriodList``
     - ``0,100``
     - 0, 10-100 in steps of 10, 150-1000 in steps of 50 (ms)
     - Reservation periods allowed in the pool (``sl-ResourceReservePeriodList``)
   * - ``MaxNumPerReserve``
     - 3
     - 2, 3
     - PSSCH resources that an SCI can indicate (``sl-MaxNumPerReserve``)
   * - ``PsfchPeriod``
     - 0
     - 0 (no PSFCH), 1, 2, 4
     - PSFCH period in slots (``sl-PSFCH-Period``)
   * - ``MinTimeGapPsfch``
     - 3
     - 2, 3
     - Minimum gap in slots from a PSSCH to its PSFCH (``sl-MinTimeGapPSFCH``)
   * - ``ThresRsrp``
     - -128 dBm
     - even, -128 to 0 dBm
     - All entries of ``sl-Thres-RSRP-List``
   * - ``ProbResourceKeep``
     - 0
     - 0 to 1
     - Probability of keeping the resource at reselection (``sl-ProbResourceKeep``)
   * - ``MaxTxTransNumPssch``
     - 5
     - 1-32
     - Maximum transmissions of a TB on the PSSCH, including the first (``sl-MaxTxTransNumPSSCH``)

.. list-table:: ``NrSlUeMac`` (set with ``SetPc5MacAttribute()``)
   :header-rows: 1
   :widths: 30 20 50

   * - Attribute
     - Default
     - Description
   * - ``ActivePoolId``
     - 0
     - ID of the resource pool used for transmission and reception
   * - ``EnableSensing``
     - true
     - Sensing-based resource selection; if false, random selection
   * - ``MaxSidelinkProcess``
     - 16
     - Number of sidelink HARQ processes
   * - ``MaxSidelinkProcessMultiplePdu``
     - 4
     - Number of HARQ processes that SPS grants may use
   * - ``MinTimeGapProcessing``
     - 2
     - Slots needed to process PSFCH feedback before a retransmission
   * - ``ResourcePercentage``
     - 20
     - Minimum percentage of candidate resources left after sensing
   * - ``SlMaxNumConsecutiveDtx``
     - 0
     - ``sl-maxNumConsecutiveDTX`` for HARQ-based RLF detection; 0 disables it
   * - ``T1``
     - 2
     - Start of the selection window, in slots
   * - ``T2``
     - 33
     - End of the selection window, in slots (at least T2min; limited by the packet delay budget)
   * - ``Tproc0``
     - 255
     - T_proc,0 in slots; 255 selects the TS 38.214 value for the numerology

.. list-table:: ``NrSlUeMacSchedulerDefault`` (set with ``SetSlSchedulerAttribute()``)
   :header-rows: 1
   :widths: 30 20 50

   * - Attribute
     - Default
     - Description
   * - ``AllowSupplementalDynamicGrants``
     - true
     - Add dynamic grants when an SPS grant is too small for its queue
   * - ``DefaultMcs``
     - 0
     - MCS used when no MCS controller is configured
   * - ``IdealSchedLevel``
     - None
     - Knowledge of other UEs' grants used to filter candidates (None, Global, LocalUnicast)
   * - ``McsController``
     - (none)
     - Optional MCS controller (see Adaptive MCS control)
   * - ``MinimumSpsGrantSize``
     - 0
     - Minimum SPS grant size, in bytes
   * - ``PriorityToSps``
     - true
     - Prefer SPS logical channels on a priority tie
   * - ``SlotSkipOnMcsControllerNullopt``
     - true
     - Skip the slot if the MCS controller returns no MCS; if false, use MCS 0
   * - ``SpsReselectionThreshold``
     - 65535
     - Buffer size, in bytes, that triggers SPS grant reselection
   * - ``WholeSlotExclusion``
     - false
     - Exclude a whole slot when any of its resources is sensed as used

.. list-table:: ``NrSlUeRrc``
   :header-rows: 1
   :widths: 30 20 50

   * - Attribute
     - Default
     - Description
   * - ``SignallingPacketDelayBudget``
     - 20 ms
     - Packet delay budget of signalling logical channels

.. list-table:: ``NrSlUePhy``
   :header-rows: 1
   :widths: 30 20 50

   * - Attribute
     - Default
     - Description
   * - ``RsrpFilterPeriod``
     - 200 ms
     - L1 filter period for SD-RSRP and SL-RSRP; if SD-RSRP is used, set it to four
       times the discovery interval

.. list-table:: ``NrSlSpectrumPhy``
   :header-rows: 1
   :widths: 30 20 50

   * - Attribute
     - Default
     - Description
   * - ``DisableSci2ErrorModel``
     - true
     - Treat SCI-2A decoding as always successful (already in the data curves)
   * - ``DropTbOnRbOnCollision``
     - false
     - Drop TBs with colliding RBs regardless of SINR
   * - ``SlCtrlErrorModelEnabled``
     - true
     - Apply the error model to the PSCCH
   * - ``SlDataErrorModelEnabled``
     - true
     - Apply the error model to the PSSCH
   * - ``SlErrorModelType``
     - NrSlStaticErrorModel
     - Sidelink error model (set with ``SetSlErrorModelTypeId()``)

.. list-table:: ``NrSlRlcUm``
   :header-rows: 1
   :widths: 30 20 50

   * - Attribute
     - Default
     - Description
   * - ``DiscardTimerMs``
     - 0
     - Discard timer in ms; 0 uses the packet delay budget
   * - ``DiscardTimerScale``
     - 1
     - Factor applied to the discard timer
   * - ``EnablePdcpDiscarding``
     - true
     - Discard packets when the PDCP SDU is passed to RLC
   * - ``MaxTxBufferSize``
     - 10240
     - Transmission buffer size, in bytes
   * - ``OutOfOrderDelivery``
     - true
     - Deliver SDUs out of order instead of waiting for t-Reordering
   * - ``ReorderingTimer``
     - 100 ms
     - t-Reordering timer

.. list-table:: ``NrSlStaticErrorModel``
   :header-rows: 1
   :widths: 30 20 50

   * - Attribute
     - Default
     - Description
   * - ``ExtrapolationLimit``
     - 0.0001
     - TBLER below which the extrapolation returns zero
   * - ``Threshold``
     - 0.01
     - TBLER above which curves are interpolated; below it they are extrapolated

.. list-table:: ``NrSlEpaErrorModel``
   :header-rows: 1
   :widths: 30 20 50

   * - Attribute
     - Default
     - Description
   * - ``ExtrapolationLimit``
     - 0.0001
     - TBLER below which the extrapolation returns zero
   * - ``Threshold``
     - 0.01
     - TBLER above which curves are interpolated; below it they are extrapolated

.. list-table:: ``NrSlIdealMcsController``
   :header-rows: 1
   :widths: 30 20 50

   * - Attribute
     - Default
     - Description
   * - ``AdaptiveGroupcastMcs``
     - false
     - Groupcast MCS is the lowest supported by the stored unicast measurements
   * - ``DynamicNumTx``
     - false
     - Choose the smallest number of transmissions that fits the TB
   * - ``FilterWindowSize``
     - 5
     - SINR samples kept per destination
   * - ``GroupcastL2Id``
     - 254
     - Destination L2 ID to which adaptive groupcast MCS applies
   * - ``GroupcastStalenessTime``
     - (no limit)
     - Age after which a destination is left out of the groupcast MCS
   * - ``GroupcastTargetBler``
     - 0.1
     - Target TBLER of the adaptive groupcast MCS
   * - ``HarqAwareTarget``
     - false
     - Apply TargetBler after HARQ combining instead of to the first transmission
   * - ``Margin``
     - 0
     - Margin in dB subtracted from the SINR
   * - ``MaximumL2Id``
     - 200
     - Highest destination L2 ID that is controlled
   * - ``StalenessTime``
     - 10 s
     - Time without samples after which a destination reverts to MCS 0
   * - ``TargetBler``
     - 0.1
     - Highest allowed TBLER of the selected MCS

.. list-table:: ``NrSlOllaMcsController``
   :header-rows: 1
   :widths: 30 20 50

   * - Attribute
     - Default
     - Description
   * - ``CqiPeriod``
     - 100 ms
     - Period of CQI updates; 0 uses every SINR sample
   * - ``DynamicNumTx``
     - false
     - Choose the smallest number of transmissions that fits the TB
   * - ``EnableClamping``
     - true
     - Stop adjusting the offset when the MCS is at 0 or 28
   * - ``ErrorModel``
     - NrSlEpaErrorModel
     - Error model used to predict the TBLER
   * - ``HarqAwareTarget``
     - false
     - Apply TargetBler after HARQ combining instead of to the first transmission
   * - ``MaxSinrDelta``
     - 15
     - Upper bound of the OLLA offset, in dB
   * - ``MaximumL2Id``
     - 200
     - Highest destination L2 ID that is controlled
   * - ``MedianFilterSize``
     - 5
     - SINR samples over which the receiver-side filter is applied; 1 disables it
   * - ``MinSinrDelta``
     - -15
     - Lower bound of the OLLA offset, in dB
   * - ``OffsetDecayRate``
     - 2
     - Rate, in dB/s, at which the offset decays to zero during recovery; 0 disables it
   * - ``OffsetRecoveryDelay``
     - 200 ms
     - Time without a feasible MCS before the offset starts to decay
   * - ``PenaltyStep``
     - 1
     - Offset reduction in dB on a NACK (the ACK step is derived from it)
   * - ``RxPsschDelay``
     - 4 ms
     - Delay before a received SINR sample is used
   * - ``StalenessTime``
     - 10 s
     - Time without samples after which a destination reverts to MCS 0
   * - ``TargetBler``
     - 0.1
     - Target TBLER

.. list-table:: ``NrSlThompsonSamplingMcsController``
   :header-rows: 1
   :widths: 30 20 50

   * - Attribute
     - Default
     - Description
   * - ``DecayInterval``
     - 100 ms
     - Interval of the time-based decay of arms that are not visited
   * - ``DiscountFactor``
     - 0.99
     - Decay factor per observation; 1 means no decay
   * - ``MaximumL2Id``
     - 200
     - Highest destination L2 ID that is controlled
   * - ``McsIndex``
     - (MCS 0-28)
     - Candidate MCS values (arms)
   * - ``PropagateOutcomes``
     - false
     - Count successes for lower MCS and failures for higher MCS too
   * - ``TargetBler``
     - 0.1
     - Highest allowed TBLER of the selected MCS

.. _NrSlExamples:

NR sidelink examples
====================

This section describes the sidelink example programs, which are found in
``examples/sidelink``.

.. _cttcNrV2xDemoSimple:

cttc-nr-v2x-demo-simple.cc
##########################

This is a simplest example describing how to setup an NR sidelink out-of-coverage
simulation using the 3GPP channel model from TR 37.885. This example simulates a
simple topology consist of 2 UEs placed 20 m apart, where UE-1 transmits,
and UE-2 receives.

With the default configuration, the example will create a flow that will
go through a subband or bandwidth part. For that,
specifically, one band with a single CC, and one bandwidth part is used.

The example will print on-screen the average Packet Inter-Reception (PIR)
type 2 computed as defined in TR 37.885. The code to compute the PIR is embedded
in the example, i.e., it does not use `V2xKpi` class to compute PIR. Thus, it
serves as an example to show how one could compute the PIR without using
the V2X KPI management framework. On the other hand, it also demonstrates the
use of V2X KPI management framework to save MAC and PHY layer
traces in a SQLITE database using ns-3 stats module. Moreover, since there
is only one transmitter in the scenario, the example disables sensing.

.. _nrV2xWestToEastHighway:

nr-v2x-west-to-east-highway.cc
##############################

This example setups an NR Sidelink broadcast out-of-coverage simulation
using the 3GPP V2V highway channel model from TR 37.885. It simulates a
configurable highway topology consisting of type 2 vehicular UEs (see TR 37.885 sec 6.1.2)
in each lane, which travels from west to east. When it comes to the number of
transmitting and receiving vehicular UEs, it allows two configurations:

- To make all the vehicular UEs to transmit and receive during a simulation.

- To make a middle vehicular UE per lane the transmitter, and rest of the
  vehicular UEs the receivers. In this configuration, there could be only odd
  number of vehicles per lane.

Note, it does not limit the number of lanes or number of  vehicular UEs per
lane. With the default configuration, it uses one band with a single CC, and
one bandwidth part.

Moreover, this example fully utilizes the V2X KPI management framework and saves
RLC, MAC, PHY layer traces in a SQLITE database using ns-3 stats module. At the
end of the simulation, using the KPI management framework it computes the
following V2X KPIs:

- Average PIR delay for a fixed range of 200 m

- Average PRR for a fixed range of 200 m

- Throughput (by considering all the links)

- Simultaneous PSSCH Tx from MAC

- PSSCH TB corruption

These KPIs are written in the same database where traces are written. This example,
also provides an option to generate GNU plot scripts to plot initial positions
of the vehicles in the scenario, and also to generate a GIF to see the mobility
of the vehicles.

.. _slHarqExample:

nr-sl-harq-example.cc
#####################

This is a basic small-scale example allowing users to explore the effect
of changing HARQ modes and configuration on packet delivery ratio and
latency.

By default, a simulation scenario similar to the cttc-nr-v2x-demo-simple.cc
program is created with UEs configured to use HARQ (by default, one
groupcast sender and two receivers, as described below).  One band with a single component carrier, and one
bandwidth part, is used.  Since there
is only one transmitter in the scenario, the example disables sensing.

By default, groupcast with negative-only acknowledgement (cast type
``GroupcastNegativeOnly``) is used: the receivers send only NACKs, and the
transmitter ends a TB when no NACK is received.  For
groupcast, three UEs
are used, with one sender and two receivers.  Optionally, a unicast HARQ
configuration can be configured, in which two UEs are used with one sender
and one receiver.  Finally, a broadcast can be used, with one sending UE
and two receiving UEs, and blind retransmissions; broadcast has no HARQ
feedback, so it requires ``--psfchPeriod=0`` (or ``--harqEnabled=false``).
In all three cases, the use of retransmissions can optionally be disabled.

The transmission process is a constant bit rate application sending
at 16Kbps.  The application starts at time 2 seconds into the simulation.
The bearer is activated at time 1.9 seconds.  The simulation then runs
for sufficient time to send and receive the configured number of
application data packets (default 100).

Delay samples are calculated by the NrSlUeMac reading the timestamp
from the RlcTag attached to each transmitted packet.  The delay
samples are stored in a file 'sl-harq-example-delay.dat' with
a format of "Time delay" (units of seconds, resolution of microseconds).
Additionally, the minimum and maximum delay are tracked and output
to the terminal.

The example configures trace sinks to listen to HARQ-related traces
(PSFCH transmissions, HARQ feedback received, and HARQ IDs allocated
and deallocated) and prints those events to stdout.

The example will also output the average Packet Inter-Reception (PIR)
type 2 computed as defined in 3GPP TR 37.885.  The PIR is measured by
tracing the reception process in the receiving (PacketSink) applications.

.. _slMultiLcExample:

nr-sl-multi-lc-example.cc
#########################

This example is based on cttc-nr-v2x-demo-simple and simulates a simple
topology consisting of 2 out-of-coverage UEs, where UE-1 transmits, and UE-2
receives.

The purpose of this scenario is to show how different sidelink (SL) traffic
profiles can be configured in the simulation and associated to different
traffic flows. The scheduler then will take into consideration those traffic
profiles and grant resources accordingly during the simulation.

UE-1 has three traffic flows directed towards UE-2. Each traffic flow is
implemented by an OnOffApplication with constant rate that generates CBR
traffic for the duration of the 'trafficTime' simulation parameter. The
packet size and the data rate can be adjusted with the simulation
parameters 'udpPacketSize' and 'dataRate', respectively.
Please note that the traffic profiles described below were selected to
support the default traffic configuration of 200 bytes packets and a data
rate of 16 kbps. Changing those values without adjusting the traffic profile
accordingly may result in poor performance.
All traffic flows are sent to the multicast address, but each of them to a
different port. UE-2 listens to that address and those ports and consumes
the packets with a PacketSink application

Three different traffic profiles are created, one for each traffic flow.
The structure SidelinkInfo contains the traffic profile parameters to be
propagated in the stack. A SidelinkInfo is created for each traffic flow.
A QoS rule is created for each traffic flow associating
the corresponding SidelinkInfo, multicast address and port. Three SL data
radio bearer are created, each configured with one of the above described
QoS rules, which will result in the creation of a logical channel per traffic
flow on the stack. The scheduler (NrSlUeMacSchedulerDefault) will grant
resources for each flow according to the traffic profiles.

In this scenario we configure four parameters of the traffic profiles:

- m_dynamic: flag for whether the logical channel scheduling is dynamic scheduling (i.e., per PDU) or Semi-persistent scheduling (SPS)

- m_dstL2Id: L2 id to which the traffic will be sent

- m_priority: priority of the logical channel, from 1 (highest) to 8 (lowest), as ``sl-Priority`` in TS 38.331

- m_rri: Resource Reservation Interval for SPS scheduling

We created different configurations for the three traffic profiles. The
table below shows the simulation parameters that control which
configuration is used and the resulting values for the traffic profile
parameters of each traffic flow.

+-------------------------+-----------------------------+
|    Simulation           | Resulting traffic profile   |
|    configuration        | configuration per flow      |
+-----------------+-------+---------+---------+---------+
| Parameter       | Value | Flow 1  | Flow 2  | Flow 3  |
+=================+=======+=========+=========+=========+
| schedTypeConfig |   1   | Dynamic | Dynamic | Dynamic |
+-----------------+-------+---------+---------+---------+
| schedTypeConfig |   2   |   SPS   |   SPS   |   SPS   |
+-----------------+-------+---------+---------+---------+
| schedTypeConfig |   3   | Dynamic | Dynamic |   SPS   |
+-----------------+-------+---------+---------+---------+
| schedTypeConfig |   4   |   SPS   |   SPS   | Dynamic |
+-----------------+-------+---------+---------+---------+
| dstL2IdConfig   |   1   |   254   |   254   |   254   |
+-----------------+-------+---------+---------+---------+
| dstL2IdConfig   |   2   |   255   |   254   |   255   |
+-----------------+-------+---------+---------+---------+
| dstL2IdConfig   |   3   |    2    |   254   |   255   |
+-----------------+-------+---------+---------+---------+
| priorityConfig  |   1   |    1    |    1    |    1    |
+-----------------+-------+---------+---------+---------+
| priorityConfig  |   2   |    3    |    2    |    1    |
+-----------------+-------+---------+---------+---------+
| priorityConfig  |   3   |    1    |    1    |    2    |
+-----------------+-------+---------+---------+---------+
| priorityConfig  |   4   |    2    |    2    |    1    |
+-----------------+-------+---------+---------+---------+
| rriConfig       |   1   |   20    |   20    |   20    |
+-----------------+-------+---------+---------+---------+
| rriConfig       |   2   |   100   |    50   |   100   |
+-----------------+-------+---------+---------+---------+

Three other parameters related to the scheduling that we configure are

1. 'prioToSps' which sets the scheduler attribute 'PriorityToSps' and
   is a flag to give scheduling priority to logical channels that are
   configured with SPS scheduling in case of priority tie
2. 'harqEnabled' which, if enabled, causes the scheduler to add additional
   resources for retransmissions, and
3. 'psfchPeriod' which affects scheduling by imposing requirements on
   the number of slots between retransmission attempts

If 'psfchPeriod' is set to zero, then no PSFCH feedback channel will be
added to the resource pool, and the setting of 'harqEnabled' will instead
cause blind retransmissions to be scheduled

The default configuration is:

.. code-block:: text

  --schedTypeConfig=1 (i.e., all LCs will have dynamic (per-packet) scheduling)
  --dstL2IdConfig=1   (i.e., all LCs send to the same L2 ID of value 254)
  --priorityConfig=1  (i.e., all LCs have the same priority of value 1)
  --rriConfig=1       (i.e., all LCs have the same RRI, which doesn't matter in
                      this configuration as schedTypeConfig=1)
  --prioToSps=false   (i.e., no priority to SPS, which doesn't matter in this
                      configuration as schedTypeConfig=1)
  --harqEnabled=true  (retransmissions slots will be scheduled)
  --psfchPeriod=4     (retransmissions slots will be scheduled)

The selection of dstL2Id value configures the following:

- If the dstL2Id is 255, the CastType will be Broadcast; broadcast has no
  HARQ feedback, so with 'psfchPeriod' above zero HARQ is disabled for
  broadcast LCs

- If the dstL2Id is 254, the CastType will be GroupcastNegativeOnly

- If the dstL2Id is 2, the CastType will be Unicast

The example will print on-screen the number of transmitted and received
packets during the simulation and the average packet delay.

.. _slIdealMcsControllerExample:

nr-sl-ideal-mcs-controller-example.cc
#####################################

This is a small example using the ``NrSlIdealMcsController``.  Two UEs
communicate over a unicast link, and two packets (configurable via
'maxPackets') are sent using dynamic grants.  The first packet is sent
at MCS 0 because there is no transmission history to inform the
selection; the reception of the first packet gives the controller an SNR
observation, which changes the MCS selected for the second packet.  The
Urban Microcell (UMi) LOS path loss model from the WINNER+ B1 model is
used, so the 'distance' parameter controls the received SINR and thereby
the selected MCS.  The error model can be selected with the 'errorModel'
parameter (static or epa).

The observed output is the number of packets sent and received, the
distance, the output of the ``McsChange`` trace source of the scheduler,
and the output of the SCI-1 transmission trace that indicates the last
MCS value used.

.. _slOllaMcsControllerExample:

nr-sl-olla-mcs-controller-example.cc
####################################

This example demonstrates OLLA SINR tracking by the
``NrSlOllaMcsController`` in response to a step change in channel
conditions.  Two UEs communicate via sidelink using an SPS grant with
HARQ enabled.  The receiver starts at one distance and moves to a second
distance at a configurable slot, creating a step change in the channel
SINR.  The OLLA controller adapts its SINR estimate in response to
ACK/NACK feedback.  The Urban Microcell (UMi) LOS path loss model from
the WINNER+ B1 model is used.

The example outputs a space-delimited data file with the ground truth
channel SINR and the OLLA SINR estimate at each MCS selection event.
OLLA attributes can be set on the command line; e.g.,
``--ns3::NrSlOllaMcsController::PenaltyStep=X``.

A companion Python script, ``nr-sl-olla-mcs-controller-example.py``
(designed to be run from the top-level ns-3 directory), runs this example
with NACK penalty step sizes of 0.5, 1.0, and 3.0 dB and plots the ground
truth SINR and the three OLLA SINR estimates on a single figure,
reproducing a figure similar to Fig. 1 of [Wiesmayr2025]_.  Its
'--channel' and '--olla' arguments select the error model (static or epa)
of the channel and of the OLLA controller independently, allowing the
configuration of a model mismatch that OLLA must correct for.

.. _slThompsonSamplingMcsControllerExample:

nr-sl-thompson-sampling-mcs-controller-example.cc
#################################################

This example describes how to configure and observe the adaptive
``NrSlThompsonSamplingMcsController``.  Two UEs communicate over a
unicast link with HARQ feedback enabled, and the controller selects the
MCS for each grant based on the accumulated ACK/NACK arm statistics.
The controller type can be switched between Thompson Sampling and the
Ideal controller for comparison, and controller attributes such as the
set of candidate MCS arms (``McsIndex``) can be set on the command line.

The example writes trace files of MCS changes, arm trial results
(successes and failures), transmitted and received PSCCH/PSSCH, and
application packets, and can optionally generate gnuplot files plotting
the MCS selections and trial outcomes over time.  It also prints
on-screen summary statistics including the number of transmitted and
received packets, throughput, and the average Packet Inter-Reception
(PIR).

.. _slExample:

nr-sl-example.cc
################

This example places a configurable number of out-of-coverage UEs ('numUe',
default 2) at random positions within a disc of 20 m radius, and sends
periodic UDP traffic from each UE to the next one (UE K to UE K+1; the
last UE only receives).  Two traffic flows can be
enabled per UE: unicast traffic with dynamic grants ('enableDynTraffic',
default true) and groupcast traffic with SPS grants ('enableSpsTraffic',
default false), each with a configurable packet size.  The PSFCH period
('psfchPeriod', 0, 1, 2 or 4 slots) and the fixed MCS ('mcs') can also be
set.  A summary of the configuration and statistics on the packet
transmissions are printed at the end of the simulation.

.. _slErrorModelExample:

nr-sl-error-model-example.cc
############################

This program plots the TBLER versus SNR curves of the sidelink error models
directly from the error model API, without running a simulation.  The
'table' argument selects the static or EPA data curves, or the SCI-2 curves
('static-sci2' or 'epa-sci2').  The numerology (0 or 1), the number of
transmissions (1 to 5) and the number of RBs (10 or 50 for numerology 0, 10
or 20 for numerology 1) select one set of link-level curves, and all MCS
curves of that set are written to a gnuplot file.  With the 'snrDb'
argument, the program instead prints the TBLER at that SNR and MCS for
each number of transmissions up to 'numTx', which exercises the runtime
lookup, interpolation and HARQ composition.

.. _slErrorModelInterpExample:

nr-sl-error-model-interp-example.cc
###################################

This program is similar to ``nr-sl-error-model-example.cc``, but plots the
curves of one MCS ('mcs') while sweeping the number of RBs (10 to 100 for
numerology 0, 10 to 50 for numerology 1).  The error model interpolates
between the RB sizes for which link-level data is available, so the program
shows the curves that the model produces for allocation sizes not covered
by the data.  In the plot, curves at RB sizes with link-level data are
drawn solid and interpolated curves dashed.

.. _slErrorModelSweep:

nr-sl-error-model-sweep.cc
##########################

This program measures the PSSCH TBLER of a two-UE simulation at a
configurable SNR ('snrDb'), for comparison with the link-level reference
curves.  One UE sends 20-byte packets to the other using SPS groupcast with
blind retransmissions, over a channel with a fixed loss chosen so that the
per-RB SINR at the receiver equals the requested SNR.  Unlike the two
programs above, it exercises the full receive path (blind retransmissions,
HARQ combining and the SCI decoding stages).  It prints one line with the
configuration, the achieved SINR, the TB size, the number of RBs, the
packet and PSSCH counts, and the measured TBLER.  It is used in the
validation of the error models described in :ref:`NrSlErrorModelValidation`.

.. _slIdealMcsControllerSweep:

nr-sl-ideal-mcs-controller-sweep.cc
###################################

This program shows how the MCS selected by the ``NrSlIdealMcsController``
changes with distance.  Two UEs start at 'minDistance' apart, and one moves
away in 10 m steps every 500 ms until 'maxDistance' is reached, while
packets are sent every 250 ms, so that two packets are sent at each
distance.  The first packet at a new distance uses the MCS derived from the
SINR observed at the previous distance.  The Urban Microcell (UMi) LOS path
loss model from the WINNER+ B1 model is used, and the error model can be
static or EPA ('errorModel').  The controller margin and TBLER target can be
set with ``--ns3::NrSlIdealMcsController::Margin`` and
``--ns3::NrSlIdealMcsController::TargetBler``.  The samples of MCS, SNR and
distance are written to a data file.

A companion Python script, ``nr-sl-ideal-mcs-controller-sweep.py`` (run
from the top-level ns-3 directory), runs the program for several margins
and TBLER targets with both error models, and plots the selected MCS
versus distance.  A larger margin lowers the selected MCS at a given
distance, and a higher TBLER target raises it.
