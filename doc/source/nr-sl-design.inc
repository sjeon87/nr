.. Copyright (c) 2022 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
..
.. SPDX-License-Identifier: GPL-2.0-only

Sidelink overview
=================
The sidelink model adds direct UE-to-UE communication over the PC5 interface to
the NR module, with modifications at all layers of the protocol stack, from the
``NAS`` and down to the ``PHY`` layer.
For that, the bearer establishment and ``RRC`` layer have been fully updated
according to the sidelink ``RRC`` specification in TS 38.331. Also, ``MAC`` and ``PHY``
layers have been redesigned to implement sidelink Mode 2 procedures using sensing-based
Semi Persistent Scheduling (SPS), as described in Section III-B of [cttc-nr-v2x]_,
according to TS 38.321 for the MAC layer, and TS 38.211 and TS 38.212 for the PHY layer.
Non-persistent grants (dynamic grants) are also supported by the scheduler.
In the simulator, we focus on sidelink Mode 2 for out-of-coverage
scenarios, with broadcast, groupcast, and unicast communications, and also support both
blind retransmissions (i.e., without sidelink HARQ feedback) and sidelink HARQ-based
retransmissions. In
Table :ref:`tab-nr-sl-models`, we detail the features and functionalities that
are available in the sidelink system-level simulator.


.. only:: latex

    .. raw:: latex

        \clearpage


.. _tab-nr-sl-models:

.. table:: NR sidelink models
   :class: longtable

   +--------------------------------+----------------------------------------------------------------------------------------------------------------------------------------+
   |                                |                                                  **NR sidelink**                                                                       |
   +--------------------------------+----------------------------------------------------------------------------------------------------------------------------------------+
   | Frame structure                | TDD NR-compliant frame structure with slots and OFDM symbols                                                                           |
   |                                | of numerology-dependent length [TS38300]_:                                                                                             |
   |                                |                                                                                                                                        |
   |                                | - Frame: 10 ms, subframe: 1 ms.                                                                                                        |
   |                                | - Each subframe has :math:`2^{\mu}` slots (associated to :math:`15\times2^{\mu}` kHz SCS).                                             |
   |                                | - Numerologies :math:`{\mu}` = 0, 1, 2, 3 are supported by the MAC; the sidelink error models support                                  |
   |                                |   :math:`{\mu}` = 0, 1, 2 (static model) and :math:`{\mu}` = 0, 1 (EPA model).                                                         |
   |                                | - Each slot is composed of 14 OFDM symbols.                                                                                            |
   |                                |                                                                                                                                        |
   |                                | Bandwidth parts [cttc-nr]_:                                                                                                            |
   |                                |                                                                                                                                        |
   |                                | - One sidelink BWP per carrier, as in 3GPP, and one sidelink carrier per UE, as in Rel-16/17                                           |
   |                                |   (Rel-18 sidelink carrier aggregation is not modeled); a UE may have additional Uu BWPs.                                              |
   |                                | - The sidelink BWP can have pre-configured multiple sidelink resource pools, but only one pool                                         |
   |                                |   can be active at time.                                                                                                               |
   +--------------------------------+----------------------------------------------------------------------------------------------------------------------------------------+
   | Duplex mode                    | TDD                                                                                                                                    |
   |                                |                                                                                                                                        |
   |                                | - The TDD pattern is flexible in length and composition, and can include downlink-only slots, uplink-only slots, or flexible slots     |
   |                                |   (in which downlink and uplink transmissions can occur). An example of TDD pattern is [D F U U U].                                    |
   +--------------------------------+----------------------------------------------------------------------------------------------------------------------------------------+
   | Sidelink Resource pool         | - Sidelink transmission is only allowed in uplink-only slots, and whether an uplink slot is available for sidelink or not is specified |
   |                                |   through the SL bitmap. An example of the SL bitmap is [1 1 1 1 1 1 0 0 0], where 1 indicates that a slot is available for sidelink   |
   |                                |   and 0 that it is not.                                                                                                                |
   |                                | - Within the uplink slots available for sidelink, the symbols available for sidelink are RRC pre-configured and our default structure  |
   |                                |   is as follows: PSCCH can occupy 1 or 2 starting symbols, and depending on the PSCCH allocation, 2nd to 13th or 3rd to 13th symbols   |
   |                                |   are available for PSSCH, and the 14th symbol is left empty as a guard period.                                                        |
   |                                | - In the frequency domain, RRC pre-configures the subchannel size (in number of RBs), and as per this configured size, divides the     |
   |                                |   available bandwidth into a number of available subchannels.                                                                          |
   +--------------------------------+----------------------------------------------------------------------------------------------------------------------------------------+
   | Sidelink data/control channels | - PSSCH and PSCCH are multiplexed in time.                                                                                             |
   |                                | - PSSCH and PSCCH are sent and received quasi-omnidirectionally at the UEs.                                                            |
   +--------------------------------+----------------------------------------------------------------------------------------------------------------------------------------+
   | Error models                   | - Sidelink error models for PSCCH, SCI-2 and PSSCH, derived from NIST link-level simulations [nist-lls]_:                              |
   |                                |   static (AWGN, the default) and EPA (fading); see the Sidelink error models section.                                                  |
   |                                | - MCS Table 1 [TS38214]_.                                                                                                              |
   +--------------------------------+----------------------------------------------------------------------------------------------------------------------------------------+
   | Modulation                     | OFDM                                                                                                                                   |
   +--------------------------------+----------------------------------------------------------------------------------------------------------------------------------------+
   | Channel Coding                 | LDPC                                                                                                                                   |
   +--------------------------------+----------------------------------------------------------------------------------------------------------------------------------------+
   | MCS                            | QPSK, 16-QAM, 64-QAM                                                                                                                   |
   +--------------------------------+----------------------------------------------------------------------------------------------------------------------------------------+
   | HARQ                           | Soft combining of up to five transmissions of a TB, as captured by the sidelink error model tables.                                    |
   +--------------------------------+----------------------------------------------------------------------------------------------------------------------------------------+
   | Retransmissions                | Blind or HARQ acknowledged retransmissions, including up to a pre-configured number with retransmission combining.                     |
   +--------------------------------+----------------------------------------------------------------------------------------------------------------------------------------+
   | Resource allocation            | Sensing-based and random resource selections are supported.                                                                            |
   +--------------------------------+----------------------------------------------------------------------------------------------------------------------------------------+
   | Link adaptation                | Fixed MCS (default); optional adaptive MCS controllers (Ideal, OLLA, Thompson Sampling) for unicast destinations                       |
   +--------------------------------+----------------------------------------------------------------------------------------------------------------------------------------+
   | Antenna models                 | 3GPP-compliant [TR38802]_:                                                                                                             |
   |                                |                                                                                                                                        |
   |                                | - Antenna arrays: 1 uniform planar array per UE, :math:`M{\times}N` antenna elements, no polarization.                                 |
   |                                | - Antenna elements: isotropical and  directional radiation are supported.                                                              |
   +--------------------------------+----------------------------------------------------------------------------------------------------------------------------------------+
   | Channel models                 | 3GPP-compliant [TR37885]_, supporting Urban grid and Highway scenarios, in both sub 6 GHz and mmWave bands.                            |
   +--------------------------------+----------------------------------------------------------------------------------------------------------------------------------------+

Sidelink scope and limitations
==============================

This section collects the main limitations of the sidelink model.  Where a
limitation is explained in more detail elsewhere in this chapter, the section
concerned is named.

Features not modelled
#####################

- Mode 1 (gNB-scheduled) resource allocation; only Mode 2 (UE-selected) is
  supported, and UEs in coverage also use the sidelink preconfiguration.
- S-SSB transmission and sidelink synchronization; all UEs are assumed to be
  perfectly slot-aligned.
- Sidelink power control, including the PSFCH power control of TS 38.213
  clause 16.2.3 (see PHY transmitting procedure).
- Congestion control (CBR and CR measurement and the related transmission
  parameter limits).
- Pre-emption and re-evaluation of selected resources, including grant
  re-evaluation based on RLC queue deadlines.
- Inter-UE coordination (Rel-17), in which a UE sends other UEs sets of
  preferred or non-preferred resources, or indicates a conflict with their
  reserved resources, for use in their Mode 2 resource selection.
- SL-CSI reporting.
- PC5-RRC signalling over the air; the sidelink configuration of the UEs is
  set by preconfiguration and by the helpers.
- Vehicular small-scale fading and Doppler effects (see below).
- More than one sidelink carrier per UE (Rel-18 sidelink carrier aggregation),
  and more than one active resource pool at a time.

PHY and error models
####################

- Decoding uses a link-to-system mapping based on a wideband SINR.  The
  sidelink is intended to be used without a fast-fading channel model, such as
  the ``ThreeGpp`` fading model of TR 38.901.  Instead, any small-scale fading
  is incorporated into the error models derived from link simulations, as
  follows.  The channel applies path loss, shadowing and the channel
  condition, all of which are flat across the band, so the received signal has
  a wideband SNR, decomposed into equal per-RB SINRs.  The PHY averages the
  per-RB SINR over the allocation, which in the absence of interference
  returns this wideband value.  The sidelink error model maps it to a TBLER
  using curves from link-level simulation (see Sidelink error models).  The
  static model represents an AWGN channel.  The EPA model represents a
  pedestrian-speed fading channel whose curves already include
  frequency-selective small-scale fading.  In contrast, the Uu error models in
  this module are used with a fast-fading channel and compute an effective
  SINR with EESM.  The sidelink uses no effective-SINR mapping (neither EESM
  nor MIESM).
- If a fast-fading channel model is configured anyway, the SINR varies
  across RBs.  With the EPA model, small-scale fading is then counted twice.
  With the static model, the per-RB fading is averaged, which gives a higher
  value than an effective SINR would.
- Interference that overlaps only part of an allocation also makes the SINR
  vary across RBs.  The average is then higher than an effective SINR would
  be, so decoding is optimistic and partial collisions are largely hidden.
- No error model has been derived for vehicular channels.  The static model
  without fast fading gives a sharp cutoff of reception with distance where a
  real link degrades gradually; the EPA model omits the effects of high
  Doppler (inter-carrier interference and channel-estimation loss), and its
  curves were generated for allocations of up to 10 MHz.  The V2X examples
  use the static model with large-scale propagation from TR 37.885 only (see
  Sidelink channel models); they illustrate vehicular scenarios and KPI
  collection, and their reception statistics should not be used for
  quantitative conclusions about vehicular links.
- Numerologies 0 to 3 are supported by the MAC, 0 to 2 by the static error
  model and 0 to 1 by the EPA error model; the simulation aborts otherwise.
- Only MCS table 1 (up to 64-QAM) is used.
- The EPA error model returns a TBLER of zero where its fitted curves fall
  below the reliability threshold of the link-level data, so the low-error
  tail is truncated.
- The PSFCH is ideal: it has no error model.
- In the PSCCH symbols, the model does not transmit the part of the PSSCH
  that, in the specification, occupies the RBs not used by the PSCCH, so the
  interference in those symbols is underestimated (see PHY transmitting
  procedure).

MAC and HARQ
############

- A UE transmits at most once per slot, so grants to different destinations
  are never placed in the same slot (see MAC transmitting procedure).
- Prioritized bit rate (sPBR) is not implemented; the logical channel
  prioritization assumes sPBR = infinity and sBj > 0 for all logical channels.
- Groupcast HARQ feedback with positive-negative acknowledgement is not
  supported.  Supporting it would require the addition of a higher-layer
  configuration and API for the member IDs and the group size.  Groupcast
  with HARQ feedback uses negative-only acknowledgement (see Sidelink HARQ),
  and the ``Groupcast`` cast type aborts the simulation when HARQ feedback is
  enabled.
- Range-based negative-only acknowledgement is not supported.  SCI format 2-B,
  which carries the zone ID and communication range requirement, is not
  implemented, so every receiver that fails to decode a TB sends a NACK,
  regardless of its distance to the transmitter.
- Collisions of PSFCH transmissions and receptions due to half-duplex
  operation at the receiver are not modelled.
- The SCI carries only 8 bits of the source and 16 bits of the destination
  Layer-2 ID, so source Layer-2 IDs, and therefore the IMSIs of sidelink UEs,
  are limited to 255 (see MAC receiving procedure).

RLC and PDCP
############

- Sidelink always uses RLC UM, also for unicast; RLC AM is not available.
- The sidelink PDCP is a pass-through: it performs no reordering, duplicate
  detection, ciphering, integrity protection or header compression, so
  applications can receive packets out of order.
- The RLC receive window is never reset; after a long gap in reception, up to
  511 PDUs can be discarded (see Sidelink RLC).

MCS controllers
###############

The MCS controllers are optional; by default, the scheduler uses a fixed MCS.

- When the Ideal or OLLA controller finds that even MCS 0 misses the target
  BLER, it returns no MCS and, with the default
  ``SlotSkipOnMcsControllerNullopt=true``, the scheduler does not transmit.
  No new SINR samples then arrive, so the destination stays blocked until the
  controller's ``StalenessTime`` (default 10 s) expires, one TB is sent at
  MCS 0, and the destination may block again.  The OLLA offset recovery
  (``OffsetRecoveryDelay``) does not help when the measured SINR itself is
  too low.
- The OLLA controller's ``ErrorModel`` attribute defaults to the EPA error
  model, while the PHY defaults to the static error model; set both
  explicitly when the controller's predictions should match the channel.
- The Thompson Sampling controller and the OLLA offset learn only from HARQ
  feedback on the PSFCH.  The ``NrSlHelper`` default has no PSFCH (PSFCH
  period 0); in that case the Thompson Sampling controller keeps its prior
  and selects an essentially random MCS, and the OLLA controller acts on the
  SINR estimate alone, without any warning.
- With ``HarqAwareTarget`` enabled, the MCS is chosen for the maximum number
  of transmissions also on a logical channel with HARQ disabled, which gets
  only one transmission.

Sidelink UE architecture
========================
Figure :ref:`fig-ue-sl-data-plane` and Figure :ref:`fig-ue-sl-control-plane` show
the sidelink UE model architecture in the data plane and the control plane,
respectively, for a UE that uses sidelink on all of its bandwidth parts. The
sidelink implementation keeps the layering of the NR UE model, and extends the
``NAS``, ``RRC``, ``PDCP``, ``RLC``, ``MAC``, ``PHY`` and bandwidth part manager
classes with sidelink-specific subclasses (e.g., ``NrSlUeRrc`` is a subclass of
``NrUeRrc``). The sidelink functions of these classes interact through
sidelink-specific Service Access Point (SAP) provider and user interfaces, which
makes it easier to extend the sidelink functionality without changing the NR
SAPs. In the control plane figure, ``NrUeRrcProtocol`` denotes either of the two
RRC protocol models, ``NrUeRrcProtocolIdeal`` or ``UeRrcProtocolReal``.


.. _fig-ue-sl-data-plane:

.. figure:: figures/nr-sl-arch-ue-data-plane.*
   :align: center
   :scale: 30%

   NR Sidelink UE data plane architecture


.. _fig-ue-sl-control-plane:

.. figure:: figures/nr-sl-arch-ue-ctrl-plane.*
   :align: center
   :scale: 30%

   NR Sidelink UE control plane architecture

A UE may use sidelink on all of its bandwidth parts, or combine Uu and
sidelink (PC5) bandwidth parts, as for example a UE-to-Network relay does.
``NrSlHelper::InstallPc5UeDevice()`` installs the sidelink MAC, PHY and
spectrum PHY (``NrSlUeMac``, ``NrSlUePhy``, ``NrSlSpectrumPhy``) on all
bandwidth parts, while ``NrSlHelper::InstallUuPc5UeDevice()`` installs them
only on the given PC5 bandwidth parts and installs ``NrUeMac``, ``NrUePhy``
and ``NrSpectrumPhy`` on the others.  The attributes of the PC5 and Uu objects
are set with the ``NrSlHelper::SetPc5...Attribute()`` and
``NrSlHelper::SetUu...Attribute()`` methods, respectively.  Both install
methods then connect the sidelink stack of the bandwidth parts that have an
``NrSlUeMac`` and pass the sidelink preconfiguration to the UE ``RRC`` (see
Sidelink RRC):

.. code-block:: cpp

    auto nrSlHelper = CreateObject<NrSlHelper>();
    nrSlHelper->SetPc5MacAttribute("T1", UintegerValue(2));
    nrSlHelper->SetUuPhyAttribute("TxPower", DoubleValue(23));
    // BWP 0 is Uu, BWP 1 is PC5
    auto preconfig = CreateObject<NrSlPreconfigurationFactory>()->Create(*allBwps.at(1).get());
    NetDeviceContainer devs = nrSlHelper->InstallUuPc5UeDevice(nodes, allBwps, {1}, preconfig);


Sidelink NAS
============
The establishment and management of sessions occur at the highest layer on the
control plane, the ``NAS``. The current functionalities of the ``NAS`` layer
involve the activation of QoS flows and the mapping of uplink data packets coming
from the upper layers to the appropriate QoS flow by using QoS rules
(``NrQosRule``).  A QoS rule holds a set of packet filters, which match packets
based on IP addresses, ports, and type of service parameters, and a precedence
value that determines the order in which the rules are evaluated.

For sidelink, the modifications are similar to the ones introduced in [nist-d2d]_.
Specifically, ``NAS`` now supports the activation of sidelink bearers, mapping of
IP packets to the sidelink bearers based only on the IP destination address of
the packets, and the transmission/reception of packets in ``NAS`` OFF state to
support out-of-coverage scenarios.


Sidelink RRC
============
The ``RRC`` is the control plane protocol in charge of setting important parameters
for the session. The modifications in the ``RRC`` include the creation of the
sidelink bearers upon receiving a notification from ``NAS``, and the pre-configuration
of UEs in an out-of-coverage scenario. The model supports broadcast, groupcast and
unicast communication and, as per the standard, the creation of uni-directional
sidelink radio bearers [TS38322]_.

In a 3GPP network, the QoS of a sidelink radio bearer is identified by a
PC5 QoS Identifier (PQI).  TS 23.287 defines the standardized PQI values and
maps each to default characteristics such as the priority level and the
packet delay budget (PDB) [TS23287]_ (clause 5.4.4, Table 5.4.4-1).  The model
does not use PQIs; instead, the priority and PDB of a sidelink radio bearer
are configured directly, through the ``SidelinkInfo`` passed when the bearer
is activated.  The priority follows ``sl-Priority`` of TS 38.331: 1 is the
highest priority and 8 the lowest, and a value outside this range is rejected.
The default is 8.  The model gives sidelink SRBs priority 1 and discovery
bearers priority 2.

Regarding the UEs' pre-configuration, the model implements all RRC Information Element (IE)
needed to configure a UE [TS38331]_. This configuration is of key importance to
perform sidelink communication when the gNB is absent. These IEs are mainly used
for two purposes. The first is to configure the UE's ``PHY`` layer parameters,
e.g., numerology, symbols per slot, bandwidth, and TDD pattern. The second is to
provide the sidelink resource pool(s) information to MAC and PHY layers. The
pre-configuration describes the sidelink carrier: its sidelink BWP in
``slBwpList[0]`` and its center frequency in ``slCenterFrequency``, a simulator
field standing in for ``slAbsoluteFrequencyPointA``.
``slCenterFrequency`` (in Hz) must be set; it is matched to the central
frequency of the sidelink bandwidth part at NR-ARFCN granularity.  A UE
currently supports one sidelink carrier.
The UE ``RRC`` applies the pre-configuration to the sidelink bandwidth part
with that center frequency, whatever the index of that bandwidth part in the
UE, so that, for example, relay UEs and sidelink-only remote UEs share one
pre-configuration.  As on Uu, where the UE ``PHY`` learns the numerology and
bandwidth through the ``RRC``, the ``RRC`` configures the ``PHY`` of the
sidelink bandwidth part through the control ``PHY`` SAP with the numerology,
symbols per slot, bandwidth and RBs per RBG of ``SL-BWP-Generic`` and with the
TDD pattern.  If the bandwidth part was installed with a bandwidth
(``BandwidthPartInfo::m_channelBandwidth``, as set by ``CcBwpCreator``), the
``SL-BWP-Generic`` bandwidth must equal it, and the simulation aborts
otherwise.

The ``RRC`` is the only place where a preconfiguration is applied: the helper
passes the structure to ``NrSlUeRrc::SetNrSlPreconfiguration()`` and does not
configure the sidelink ``PHY`` or ``MAC`` from it.  A later in-coverage
configuration (SIB12 or ``SL-ConfigDedicatedNR``) would enter at the same
point.  ``NrSlPreconfigurationFactory`` builds the structure from attributes
for the common case of one sidelink bandwidth part with one pool (see
Configuring the sidelink in NR sidelink usage); the ``RRC`` checks it again
when it is applied, since a script may edit or build the structure itself.
More than one resource pool can be
configured for the sidelink BWP through ``RRC``. We note that, in spite of
supporting multiple resource pools per BWP, only one pool can be active at one
time [TS38321]_. Moreover, differently
from the standard, which uses separate pools for transmission and reception [TS38331]_,
our model uses the same active pool for both.

Finally, for the sake of simplifying the implementation we have taken some
assumptions for the configuration of a TDD pattern, sidelink bitmap and the
resource reservation period in the simulator. In particular, one should
always respect the following conditions while configuring these parameters.

 #. The size of a sidelink bitmap should always be a multiple of the number of
    UL slots in a TDD pattern because if its size is not multiple of the number
    of UL slots, we can not construct the physical bitmap which could be applied
    repeatedly throughout a simulation.

 #. The resultant physical bitmap size should always be the multiple of resource
    reservation period used in the simulation. This is adopted to guarantee that
    once a slot is selected for sidelink communications, it is available for
    sidelink after the resource reservation period in ms and the sensing-based
    resource selection mechanism of neighboring UEs can operate adequately,
    which receive the resource reservation period of other UEs in SCI stage 1.

The RRC also implements the calculation and storing of L3 RSRP measurements.
This includes SD-RSRP, which corresponds to RSRP measurements based on received
discovery messages, and SL-RSRP, which corresponds to all other PC5 messages
received from a destination. The collection of these measurements can be enabled
which also makes use of the SL-RemoteUE-Config defined in Section 6.3.5 of
[TS38331]_, which includes a RSRP threshold, filter coefficient, and hysteresis,
that is used to indicate the eligibility of relays to the service layer.

The PHY averages the measurements over the ``RsrpFilterPeriod`` attribute of
``NrSlUePhy`` and reports them to the RRC once per period. If a period has no
SD-RSRP measurement of a known UE, the RRC advances the L3 filter with a
measurement of zero power, so that the filtered value of a UE that is no longer
heard decays. This behavior is a modeling choice; [TS38331]_ does not specify the
case. The period should therefore be four times the discovery interval, which is
the rate at which Section 12.10.2 of TS 38.133 requires a remote UE to measure its
selected relay UE.

.. _sec-pdcp:

Sidelink PDCP
=============
The changes introduced in ``PDCP`` layer are in line with LTE sidelink [nist-d2d]_.
In particular, when it comes to sidelink, it is no longer possible to uniquely
identify a logical channel only based on its LCID. With sidelink communications,
UEs independently assign the LCIDs to logical channels for each
destination (i.e., Layer 2 group ID) to which they are transmitting. Thus, it is
impossible for UEs to identify the packets if multiple transmitting UEs select
the same LCID for the same group. To solve this, two more identifiers, i.e.,
source Layer-2 ID and destination Layer-2 ID, are included to identify the
transmitting UE [TS38300]_.



Sidelink RLC
============
Sidelink uses RLC Unacknowledged Mode (UM) for broadcast, groupcast and unicast,
implemented in class ``NrSlRlcUm``. It follows the LTE UM procedures of TS 36.322,
with a 10-bit sequence number (SN) and a reordering window of 512. By default
(attribute ``OutOfOrderDelivery`` true), the receiving entity delivers each complete
SDU as soon as it is received. An SDU segmented across PDUs is held by SN and
reassembled when all its segments have arrived, in any order.

The receiving entity initializes its state from the first PDU it receives and never
resets it. If a receiver misses 512 or more consecutive PDUs on a logical channel,
or the peer's transmitting entity is re-created while the receiving entity persists,
the new SNs can fall behind the receive window and up to 511 PDUs are discarded
until the SNs catch up with it.


Sidelink MAC
============
The UE's ``MAC`` layer has been extensively modified to transmit and receive
sidelink transmissions. In the following, we explain these procedures in detail.
The sidelink implementation is found in class ``NrSlUeMac`` while the uplink
and downlink are found in the base class ``NrUeMac``.  Furthermore, the scheduling
implementations are separated into different classes, and the base class
``NrSlUeMacScheduler`` defines the interface between schedulers and the
``NrSlUeMac``.

Transport Block size calculation
################################

The Transport Block (TB) is a MAC layer PDU passed to and from the PHY layer.
It can contain multiple MAC SDUs (from possibly different logical channels), which are
equivalently RLC PDUs arriving at the MAC layer. The TB contains MAC subheaders
and possibly control elements (such as Inter-UE Coordination messages, CSI reporting,
DRX, etc.). The SCI-2A is technically outside of the TB (it is a PHY control header)
although it is multiplexed with the TB on the PSSCH.

Transport Block sizes take discrete values and if the MAC SDUs do not fully fill the
available TB size, padding is added.  The size is determined by a number of factors, including:

- the number of resource blocks
- the number of PSSCH symbols in a slot
- the MCS
- the MCS table (whether table 1 (64 QAM) or table 2 (256 QAM); the sidelink model uses table 1)
- the MIMO rank (in ns-3 sidelink, assumed to be 1)
- the number of DMRS symbols in a slot
- the number of resource elements used for SCI-1 and SCI-2 control messages

The calculation of TB size is performed in `NrSlCommResourcePool::GetTransportBlockSize`.
and follows TS 38.214 Section 8.1.3.2 [TS38214]_, and is also ported from and aligned
with the calculation in the NIST Sidelink Link Level Simulator [nist-lls]_.

The number of PSSCH symbols used in the calculation is that of the specification,
``sl-LengthSymbols`` minus two, less three more in a slot with PSFCH.  This count does not
depend on the PSCCH length, because in the specification PSCCH occupies part of the
first PSSCH symbols, and its resource elements are subtracted as SCI-1 overhead.  The
count differs from the PSSCH duration that the |ns3| PHY transmits, which starts after
the PSCCH symbols; the two are the same only for a PSCCH of one symbol.  The calculation
supports any combination of ``sl-StartSymbol``, ``sl-LengthSymbols``, and a PSCCH of one,
two, or three symbols.  The following are fixed: two DMRS symbols per slot, rank 1,
no additional overhead (``sl-X-Overhead``), and an SCI-2 size that corresponds to SCI
format 2-A.  The TB size is zero if the overhead leaves no resource elements for data.

The main use of TB size calculation is in support of resource selection (also in [TS38214]_).
The scheduler determines how many resources to try to select by relating the data demand
(number of RLC bytes that it is trying to schedule for a destination) to the capacity
provided by a TB, assuming one or more contiguous subchannels are used in a slot.  The
other uses relate to resource re-selection or SPS periodic re-evaluations (neither of
which are presently implemented in ns-3).

The discrete Transport Block sizes calculated from the process defined in TS 38.214 represent
an estimate or baseline of the number of bytes that can be sent in a slot (i.e., estimating
a likely number of REs that will be available), but in practice, the actual capacity will
vary slightly from slot to slot, due to presence or absence of PSFCH, CSI-RS, or other signaling.
The TB size will remain fixed for the duration of the HARQ process (including retransmissions)
but the PHY will perform a process known as "rate matching" via the LDPC-encoded circular
buffer to align the number of LDPC-encoded bits of the transport block with the capacity of
the slot.  If needed, the PHY will "puncture" the LDPC codeword and send fewer coded bits,
or, conversely, the PHY may perform bit repetition to take advantage of more available REs.
ns-3 does not actually perform LDPC encoding or rate matching (these details are abstracted
by the PHY error model), but does calculate TB sizes according to the standard and keeps each
TB size constant across the duration of its HARQ process.

MAC transmitting procedure
##########################
In out-of-coverage scenarios, UEs are required to perform the autonomous resource
selection following Mode 2, which could be based on sensing-based or random
selection procedures, as described in [TS38321]_, respectively.
The UE ``MAC`` layer is extended to provide all the information needed by
a scheduler to perform resource selection. For example, the information related
to all the LCs of destinations the UE is interested in transmitting to,
the total number of available subchannels, :math:`N_{\max\_\text{reserve}}`, the
maximum number of PSSCH transmissions, and most importantly, the ``RLC`` sidelink
Buffer Status Reports (BSRs) of each LC that indicate how much sidelink traffic
needs to be transmitted. The second important addition is the buffering of the
sensing data reported by the UE's ``PHY`` layer. This buffer behaves like a
sensing window at the time of a sensing-based resource selection. It contains
the sensing information for the interval [:math:`n-T_\text{0}, n-T_\text{proc,0}`),
where :math:`n` is the slot at which the resource selection is triggered, and
:math:`T_\text{0}` is configured by the ``RRC`` while :math:`T_\text{proc,0}`
is a ``MAC`` layer parameter. In what follows we will dive into the details of
UE's ``MAC`` layer operation to perform sensing-based resource selection.

Resource selection is triggered on slot boundaries when the scheduler is made
aware of transport blocks (TBs) buffered at the RLC layer, for which no active
grants are already configured to handle the TBs.
At slot :math:`n`, when a resource selection is triggered for a destination,
the scheduler first triggers the calculation of available resources within
a future selection window, according to the algorithm and constraints specified
in Section 8.1.4 of [TS38214]_.  Although the standard describes this calculation
of available resources as being performed at the ``PHY`` layer, in this ns-3
model, it is actually implemented in the ``NrSlUeMac`` based on sensing data
that has been provided by the ``NrSlUePhy``.  Then, for an active
pool configured by the ``RRC``, it computes the candidate resources
for sidelink transmission based on the selection window
parameters, :math:`T_\text{1}`, :math:`T_\text{2,min}`, and :math:`T_\text{2}`,
the sensing data, and the ``MAC`` history of its own transmissions.
:math:`T_\text{2}` is the ``NrSlUeMac`` attribute ``T2``, raised to
:math:`T_\text{2,min}` if it is smaller and limited to the packet delay
budget of the logical channel, if one is configured; a packet delay budget
shorter than :math:`T_\text{2,min}` sets :math:`T_\text{2}` to the packet
delay budget, as in Section 8.1.4 of [TS38214]_.  A packet delay budget
shorter than :math:`T_\text{1}` aborts the simulation.
Since the final resources must be selected based on sensing information, the MAC
follows the standard procedure described in Section 8.1.4 of [TS38214]_, to
filter out the resources from the total available ones, which could be occupied
by the other transmitting UEs.
Sensing-based selection is the default; setting the ``NrSlUeMac`` attribute
``EnableSensing`` to false instead selects resources at random among all
candidates in the selection window.
A candidate resource that overlaps a resource reserved by a sensed SCI is
excluded if the measured RSRP exceeds the threshold
:math:`Th(p_\text{RX}, p_\text{TX})`, where :math:`p_\text{RX}` is the priority
indicated in the sensed SCI and :math:`p_\text{TX}` is the priority of the
transmission being scheduled.  The 64 thresholds form the ``sl-Thres-RSRP-List``
of the resource pool [TS38331]_; they are set with the ``ThresRsrp`` attribute of
``NrSlPreconfigurationFactory`` (one value for all entries) or with
``NrSlPreconfigurationFactory::SetThresRsrpList()``, as even values from
-128 dBm to 0 dBm in which entry :math:`p_\text{RX} + (p_\text{TX} - 1) \cdot 8`
(counting from 1) holds :math:`Th(p_\text{RX}, p_\text{TX})`, and default to
-128 dBm.  If fewer than ``ResourcePercentage`` percent of the candidate
resources remain, all thresholds are raised by 3 dB and the exclusion is
repeated; the total increase is reported in the ``SensingAlgorithm`` trace.

Once the filtered candidate resources' list is
ready, the ``MAC`` layer forwards it to the scheduler.  One scheduler implementation
is provided (NrSlUeMacDefaultScheduler), which uses a default MCS
value for all transmissions but which can be configured to selectively use different
MCS values for different destinations.  The scheduler determines the necessary resource
size for a single-slot resource (i.e., one or more subchannels) to encode the pending
TB(s) for the logical channel, taking into account also the 5-bytes-overhead for
2nd-stage SCI,
and then requests the ``NrSlUeMac`` to provide candidate resources within the
desired selection window.  Once these candidate resources are returned, the
scheduler selects one (if no retransmissions are configured) or more than one
(if retransmissions are configured) resources.  If the grant is semi-persistent
(SPS), the scheduler draws a random counter known as Sidelink Resource Reselection
Counter (SLRRC) based on the user configured Resource Reservation Period (PRSVP)
value, which is used to compute :math:`C_\text{resel}`.  If :math:`K` denotes
the total number of available resources, and :math:`N_\text{PSSCH,maxTx}` is the
maximum number of PSSCH configured transmissions, then

.. math::

    N_{selected}=\begin{Bmatrix}
                   N_\text{PSSCH,maxTx} & \text{if}\ K \geq N_\text{PSSCH,maxTx}\\
                   K, & \text{otherwise}
                 \end{Bmatrix}

If feedback-based HARQ retransmissions are configured, the above
:math:`N_\text{selected}` transmissions may be further constrained, because each
retransmission must be spaced apart in time from the previous transmission such
as to allow enough time for positive ACK feedback to be returned; the scheduler
enforces this constraint.

.. note::
   When sensing is enabled, a UE's own past transmissions also exclude
   candidate resources, because a (half-duplex) UE cannot have sensed the
   slots in which it was itself transmitting.  In some configurations,
   this self-exclusion can repeatedly leave the scheduler fewer distinct
   slots than the configured number of blind retransmissions, so that
   grants are created with fewer transmissions than expected (the case
   :math:`K < N_\text{PSSCH,maxTx}` above).  The scheduler logs a warning
   (visible when ``NS_LOG`` is enabled for the scheduler at warning
   level) when this occurs.  Users needing the full number of
   transmissions can raise the ``ResourcePercentage`` attribute of
   ``NrSlUeMac`` (e.g., from its default of 20 to 40 or above): the
   sensing algorithm restores all excluded candidates whenever fewer
   than that percentage of them survive, so a higher value prevents the
   delivery of small candidate lists.

After randomly selecting the required number of slots, it then randomly the selects
the required number of contiguous subchannels computed using a fixed MCS
strategy.

Note that a fixed MCS scheduler is more applicable to broadcast communications;
an adaptive MCS scheduler may be more suitable for unicast and groupcast communications
where the CSI from the receiving UE can be acquired through the PSSCH.
The C++ class design allows for other to develop more sophisticated schedulers.

Once the grant has been scheduled (including retransmissions, and, for SPS grants,
the configured value of of PRSVP and the already drawn counters, i.e., SLRRC and
:math:`C_\text{resel}`), the grant is passed to the ``NrSlUeMac``, which prepares
a sidelink allocation valid for
the first resource reservation period, deciding also aspects like which slots from
the :math:`N_\text{selected}` have to carry the 1st-stage-SCI, the New Data
Indicator (NDI), and the Redundancy Version (RV) number of each slot.

After using these grants for a number of transmissions equal to the SLRRC,
a resource reselection is triggered at the scheduler. That is, once SLRRC
reaches zero, the UE either keeps the previous selection or selects new resources
based on the pre-configured probability of resource keep. Finally, if
:math:`C_\text{resel}` reaches zero, the resource reselection is triggered,
independently of this probability. As already discussed, our model also supports
a random resource selection. The only difference between the two approaches is
that the random resource selection procedure does not filter the slots from the
available ones before giving the list to the scheduler, so that the sensing
information is not used.

Before forwarding the sidelink packets to the ``PHY`` layer, a check is
performed at the beginning of each slot to ensure the availability of a valid
grant for that slot. If there is, the ``MAC`` layer prepares two packet bursts,
one for the 1st-stage-SCI and the second for the 2nd-stage-SCI plus data, and
assigns a HARQ process ID to the data packet. It also saves this data packet
into a HARQ buffer. We note that the
model allows to configure multiple (up to 16) sidelink HARQ
processes to allow continuous flow of data. After this, both packet bursts are
forwarded to the lower layer. Upon receiving these packet bursts, the ``PHY``,
places them in a queue to be transmitted on the configured PSCCH and PSSCH symbols.

The following attributes can be configured on the scheduler:

- **DefaultMcs**: The default MCS value used for all destinations (default: 0).
  The MCS can also be changed per-destination during runtime via the
  ``SetMcs()`` method.

- **PriorityToSps**: When logical channels with both dynamic and SPS scheduling
  types share the same highest priority, this flag determines which type is
  scheduled first (default: true, meaning SPS is prioritized).

- **WholeSlotExclusion**: When enabled, candidate resources are excluded from
  selection if any resource in the same slot is sensed as occupied
  (default: false).

- **MinimumSpsGrantSize**: The minimum RLC buffer size to trigger SPS grants,
  in bytes (default: 0).

- **SpsReselectionThreshold**: If the LC buffer size exceeds this threshold
  and the grant has been active for at least one RRI, a reselection is
  triggered (default: max uint16).

- **McsController**: An optional pointer to an ``NrSlMcsController`` object
  that can dynamically adjust the MCS for unicast destinations.

A UE transmits at most once per slot, so the scheduler does not allocate grants
to different destinations in the same slot, even on different subchannels.  This
is a limitation of both the scheduler and the ``PHY``, and both would need to
change to lift it.

The scheduler is invoked at the start of each slot via the
``DoSchedNrSlTriggerReq()`` method.  The scheduling process proceeds as
follows:

1. Check if any HARQ process IDs are available.  If not, skip to step 5.

2. Identify which destinations and logical channels need scheduling by
   calling ``GetDstsAndLcsNeedingScheduling()``.  This method iterates
   through all configured destinations and their logical channels, calling
   ``TxResourceReselectionCheck()`` for each LC.

3. For each destination/LC group needing scheduling, run the Logical Channel
   Prioritization algorithm via ``LogicalChannelPrioritization()``.

4. Attempt to allocate grants via ``AttemptGrantAllocation()``, which selects
   resources from the candidate pool and creates either dynamic or SPS grants.

5. Publish any grants that have reached the processing deadline via
   ``CheckForGrantsToPublish()``.

The ``TxResourceReselectionCheck()`` method determines whether a logical
channel requires a new or updated grant.  The conditions differ for dynamic
and SPS grants:

**Dynamic grants:**

A dynamic LC passes the check if:

- The LC has data in its buffer (buffer size > 0), and
- Either the destination has no existing grants, or the LC buffer size
  exceeds the total capacity already allocated to existing dynamic grants
  for that LC.  The allocated capacity is computed by summing the
  ``slRlcPduInfo`` sizes across all unpublished grants for the LC.

Dynamic grants are not subject to reselection; once the grant is used, a
new grant must be created for subsequent transmissions.  When the buffer
exceeds existing allocations (e.g., because new data arrived after the
initial grants were created, or because the RLC reports residual data after
partial dequeues), additional grants are created for the unallocated excess.

**SPS grants:**

An SPS LC passes the check if any of the following conditions are met:

- The LC has data but no active grant (fresh grant required)
- The buffer size exceeds ``SpsReselectionThreshold`` and at least one
  RRI has elapsed since grant creation
- The ``slResoReselCounter`` has reached zero and the resource keep
  probability test fails (random reselection per TS 38.321)

When ``slResoReselCounter`` reaches zero but the probability test succeeds,
the counter is redrawn and the existing grant is retained.  The kept
resources continue on the same periodic pattern from the first reservation
period that starts at least T1 slots after the data arrives; periods that
passed while the buffer was empty are skipped.  If a kept slot overlaps
another grant of the UE, the grant is reselected instead.

Logical Channel Prioritization
##############################

The LCP algorithm implemented in ``LogicalChannelPrioritization()`` follows
TS 38.321 Section 5.22.1.4.1.  The algorithm:

1. **Selects a destination**: The destination with the highest-priority LC
   (the lowest priority value) is selected.  If multiple destinations share
   the same highest priority, one is selected randomly.

2. **Selects scheduling type**: Among the selected destination's LCs, the
   scheduler determines whether to create a dynamic or SPS grant based on
   the ``PriorityToSps`` attribute and the scheduling types of the
   highest-priority LCs.

3. **Groups compatible LCs**: For SPS grants, only LCs with the same
   Resource Reservation Interval (RRI) can share a grant.  LCs with
   different RRIs are excluded at this step.

4. **Calculates resource requirements**: The scheduler calculates the
   total buffer size across all selected LCs.  For dynamic grants, if
   unpublished grants already exist for the same LCs, the scheduler
   subtracts the already allocated capacity from the buffer size.  Each
   existing grant's effective data drain is reduced by a per-segment RLC
   header overhead estimate (2 bytes), because segmentation across
   multiple TBs introduces RLC headers that were not accounted for in the
   original buffer status report from the RLC (the RLC counts header
   bytes as if one transmission opportunity took its whole buffer).  The
   scheduler then determines the minimum number of subchannels (L_subCH)
   required to
   accommodate the (adjusted) buffer at the configured MCS.  For dynamic
   grants, the scheduler also computes the number of TBs needed to drain
   the buffer via ``CalculateNumTbNeeded()``.  When multiple TBs are
   needed, this calculation further reduces the effective capacity per TB
   by the same RLC header overhead to avoid underestimating the number of
   TBs required.

5. **Obtains candidate resources**: The scheduler calls
   ``GetCandidateResources()`` on the MAC to obtain the set S_A of
   available resources within the selection window, filtered according
   to the sensing algorithm in TS 38.214 Section 8.1.4.

6. **Filters candidates**: The ``FilterTxOpportunities()`` method removes
   candidates that overlap with already-scheduled grants (both published
   and unpublished).

7. **Allocates bytes to LCs**: The available TB capacity is distributed
   among the selected LCs, with LCs of equal priority receiving equal
   allocations.

Once resources are selected, grants are created via ``AttemptGrantAllocation()``:

**Dynamic grants (per-PDU):**

Dynamic grants are created by ``CreateSinglePduGrant()``.  When the buffer
requires multiple TBs (as computed by ``CalculateNumTbNeeded()``), a
separate grant is created for each TB, each consuming one HARQ process ID.
If the number of TBs exceeds the available HARQ process IDs, the scheduler
creates as many grants as HARQ IDs allow.  As HARQ IDs are freed (after
transmission and feedback), ``TxResourceReselectionCheck()`` detects the
remaining unallocated buffer and triggers additional grants.  Each grant:

- Is allocated a HARQ process ID with a timeout based on the grant duration
  and PSFCH configuration
- Contains one new data indication (NDI) slot and zero or more
  retransmission slots, depending on ``SlMaxTxTransNumPssch``
- Is published when it reaches the processing deadline (T1 slots
  before the first transmission)
- Is erased after transmission and HARQ feedback (if enabled)

**SPS grants:**

SPS grants are created by ``CreateSpsGrant()`` and ``CreateSpsGrantInfo()``:

- A Sidelink Resource Reselection Counter (``slResoReselCounter``) is drawn
  randomly based on the RRI, per TS 38.321 Section 5.22.1.1
- The grant is projected forward for ``slResoReselCounter`` RRI periods,
  creating a set of future slot allocations
- A single HARQ process ID is allocated for the entire grant duration
- Grants are published one RRI period at a time as they reach the
  processing deadline
- The ``slResoReselCounter`` is decremented each time a grant is published

**Supplemental dynamic grants for SPS LCs:**

When an SPS LC accumulates more data than its periodic grant can carry
(e.g., due to jitter causing two packets to queue before the next grant),
the scheduler can create a supplemental dynamic grant to drain the excess.
LCs eligible for supplemental grants are tracked, per destination, in
``m_supplementalLcIds``.
When ``TxResourceReselectionCheck()`` identifies that the buffer for such
an LC exceeds the capacity of its existing SPS grant, the LCP algorithm
creates a one-shot dynamic grant.  The buffer size used for this
supplemental grant is reduced by the capacity already allocated to the
existing SPS grant, so only the unallocated excess is scheduled.

The scheduler selects resources from the candidate pool using one of two
methods, depending on whether HARQ feedback is enabled:

**Blind retransmissions (HARQ enabled, PSFCH period = 0):**

The ``SelectResourcesForBlindRetransmissions()`` method randomly selects
up to ``SlMaxTxTransNumPssch`` resources without regard to the minimum
time gap constraint.  The selected slots can still be indicated by a prior
SCI, as described below for HARQ with feedback.

**HARQ with feedback:**

The ``SelectResourcesWithConstraint()`` method selects resources such that:

- Each retransmission slot is separated from the previous slot by at least
  the minimum time gap required for PSFCH feedback processing
- Retransmission slots can be indicated by the SCI 1-A time resource
  assignment field

The minimum time gap is calculated by ``IsMinTimeGapSatisfied()`` based on
the ``MinTimeGapPsfch`` and processing delay parameters.

``IsReservationWindowSatisfied()`` checks the SCI constraint.  The time resource
assignment field can indicate resources up to 31 slots of the resource pool
apart, so each selected slot must be within 31 pool slots of the preceding
selected slot.  The resource pool parameter ``sl-MaxNumPerReserve`` is the
maximum number of resources that an SCI 1-A can indicate, including its own
resource; as in TS 38.331, it takes the value 2 or 3.  It does not set the
number of transmissions of a TB, which is set by ``SlMaxTxTransNumPssch`` (or
by the MCS controller).  As in the standard, every transmission carries an SCI
1-A, which indicates its own resource and the following selected resources, up
to ``sl-MaxNumPerReserve`` in all, that are within 31 pool slots of it; an SCI
may thus indicate fewer resources than ``sl-MaxNumPerReserve``.  Since the SCI
of each transmission indicates at least the next one, the only condition on the
selection is the distance to the preceding selected slot.  A candidate that
fails this condition is discarded, so a grant can have fewer resources than
``SlMaxTxTransNumPssch`` when the selection window is wider than 31 pool slots.

The standard does not use the terms "unpublished" or "published" but they
are used herein to describe the pipeline between scheduling actions and
data transmission.
Grants transition from "unpublished" to "published" state when they reach
the processing deadline, defined by the ``T1`` parameter (default: 2 slots).
The ``CheckForGrantsToPublish()`` method:

1. Iterates through unpublished grants for all destinations
2. For grants whose first slot is within T1 slots of the current time:

   - Extracts the NDI slot and associated retransmission slots
   - Expands per-LC dequeue sizes to use the full TB payload capacity.
     The per-LC sizes in ``slRlcPduInfo`` are set at grant creation time
     based on the buffer size at that moment, but the TB may have more
     capacity than was originally requested.  By expanding the dequeue
     sizes at publication time, the RLC can send additional data that
     arrived after the grant was created, up to the full TB capacity.
   - Calls ``SchedNrSlConfigInd()`` on the MAC to deliver the grant
   - For SPS grants, decrements ``slResoReselCounter``
   - For dynamic grants, erases the grant from the scheduler

Published grants are tracked to prevent overlapping resource selection in
future scheduling decisions.

The scheduler coordinates with ``NrSlUeMacHarq`` for HARQ process ID
allocation:

- **Dynamic grants**: A process ID is allocated with a timeout slightly
  beyond the last scheduled transmission slot.  The ID is deallocated
  when a HARQ ACK is received or when the timeout expires.

- **SPS grants**: A process ID is allocated with a timeout of
  ``(slResoReselCounter + 1) * RRI``, providing margin for the
  scheduler to renew the timer upon resource keep.  The same process
  ID is reused across all RRI periods of the grant.

The ``NrSlUeMacSchedulerDefault`` class provides the following trace sources:

- **SchedulingReport**: Fired when a grant is created, providing detailed
  information about the scheduling decision including candidate resources,
  transmission parameters, and existing grants.

- **McsChange**: Fired when the MCS for a destination is changed via
  ``SetMcs()``.

The ``NrSlUeMacScheduler`` class provides the following trace sources:

- **GrantCreated**: (inherited from base class) Fired when a grant is
  created.

- **GrantPublished**: (inherited from base class) Fired when a grant is
  published to the MAC.


Adaptive MCS control
####################

By default, link adaptation is static: all transmissions use the
scheduler's ``DefaultMcs`` attribute value, which can be overridden
per destination at runtime via the ``SetMcs()`` method.  As an
alternative, an adaptive MCS controller can be attached to the scheduler
(via the ``McsController`` attribute, or
``NrSlHelper::SetSlMcsControllerTypeId()``) to select the MCS for each
grant based on information observed during the simulation.

The MCS selected for a grant determines, together with the TB size, the
number of subchannels that must be reserved: a higher MCS packs the TB
into fewer subchannels, reducing channel occupancy and concentrating the
transmit power into fewer RBs, at the cost of requiring a higher SINR to
decode.  The MCS cannot change across the HARQ retransmissions of a TB
(whose receptions are soft-combined), so the controller is consulted when
a grant is created.  For SPS grants, the controller is consulted again when
each reservation period is published (see ``ConfirmGrantMcs()`` below); a
new MCS applies to that period's TB and its retransmissions and to later
periods, and the TB size is recomputed.  The new MCS is rejected, keeping
the previous one, if the allocated subchannels cannot carry a minimal
useful TB at that MCS.

``NrSlMcsController`` is the abstract base class, with two entry points.
When the scheduler creates a grant, it sweeps candidate allocation widths
and calls ``GetGrantParams()`` at each exact width; the controller returns
the selected MCS, the per-grant number of transmissions (numTx) to
announce in the SCI-1A, and the TB size it predicts deliverable at that
width, or no MCS if nothing is deliverable there.  The scheduler compares
the deliverable TB size to the requested one to decide whether to widen
the allocation or accept a smaller transport block, so that data continues
to flow rather than stalling the logical channel.  If the controller returns
no MCS at any width, the scheduler attribute ``SlotSkipOnMcsControllerNullopt``
decides: when true (the default), no grant is created in that slot; when false,
the scheduler falls back to MCS 0, trying the widest allocation first.  The
same attribute applies when ``ConfirmGrantMcs()`` returns no MCS for a period of
an SPS grant: the period is skipped without decrementing the reselection
counter, or it is sent at MCS 0.  When an SPS grant is
published, the scheduler calls ``ConfirmGrantMcs()``, which re-selects the
MCS at the grant's fixed allocation width and fixed per-TB transmission
count; this selection is payload-independent, and the scheduler decides
payload adequacy after the call.  Controllers act only on unicast
destinations; the ``MaximumL2Id`` attribute (default 200) bounds the
destination L2 IDs subject to control, and controllers return MCS 0 for
destinations with higher L2 IDs (e.g., broadcast and groupcast).  The base
class provides ``GrantSelection`` and ``McsConfirmation`` trace sources
reporting each selection, and the controllers below each provide a
``TrialResult`` trace source reporting HARQ feedback outcomes attributed
to the MCS in use.

Three controllers are provided:

``NrSlIdealMcsController`` is an ideal (or oracle) controller.  It learns
the SNR at each destination by direct inspection of the receiving UE's
PHY traces (rather than through any standardized feedback channel),
estimating the channel as the best width-normalized sample among the
last ``FilterWindowSize`` receptions, so that the estimate can track a
fading link downward once pre-fade samples age out of the window.  The
estimate is adjusted to the queried allocation width, and the configured
error model selects the highest MCS whose predicted effective BLER at
that width does not exceed the ``TargetBler`` (default 0.1).  A
``Margin`` (in dB) can be subtracted from the SNR before the error model
lookup.  In the absence of reception history, or when no sample has been
received for ``StalenessTime``, MCS 0 is used.  Because it has access to
the ground-truth receive SNR and to the channel's error model, this
controller indicates what a practical scheme could at best achieve, and
serves as a reference point for evaluating the others.

All MCS values are evaluated in the selection, rather than searching for the
first MCS that misses the target, because TBLER is not monotonic in the MCS index:
the error model reproduces measured TBLER inversions at the modulation order
boundaries (see the Sidelink error models section).  The selection keeps the
highest MCS index that meets the target; MCS table 1 has a small spectral
efficiency decrease from MCS 16 to MCS 17, so when both meet the target, MCS 17
is selected although MCS 16 is slightly more efficient.

``NrSlThompsonSamplingMcsController`` is a multi-armed bandit adapted
from the Wi-Fi Thompson Sampling rate control implementation
(``ThompsonSamplingWifiManager``), with one arm per MCS value (0-28 by
default, configurable via ``McsIndex``) per destination.  Each arm
maintains exponentially-weighted success and failure counts forming a
Beta posterior.  When an MCS is requested, the controller samples each
arm's posterior and selects the highest MCS whose sampled success
probability meets the target success rate (1 - ``TargetBler``); if no arm
qualifies, MCS 0 is selected.  HARQ ACK/NACK feedback updates the
corresponding arm; optionally (``PropagateOutcomes``), successes also
count for all lower MCS arms and failures for all higher MCS arms.
Statistics are aged out via a per-observation ``DiscountFactor`` and a
time-based decay (``DecayInterval``) applied to arms not recently used,
purging stale state.  This controller uses no SNR or CQI information.

``NrSlOllaMcsController`` implements Outer Loop Link Adaptation (OLLA)
following Algorithm 1 of [Wiesmayr2025]_, adapted to consume sidelink
HARQ feedback and to select MCS at the resource pool's subchannel
granularity.  The controller maintains, per destination, a SINR estimate
composed of a filtered channel SINR plus a cumulative offset: each HARQ
NACK reduces the offset by ``PenaltyStep`` (in dB) and each ACK raises it
by a smaller derived step, so that the offset converges to the point
where the observed error rate matches ``TargetBler``.  The offset is
clamped to [``MinSinrDelta``, ``MaxSinrDelta``] and, by default
(``EnableClamping``), stops adapting while the selected MCS is already at
the lowest (0) or highest (28) value.  The channel SINR input is a
simplified model of CQI reporting: like the Ideal controller, this model
is allowed access to the reception SINR at the destination, but samples
are max-filtered over a ring buffer of recent receptions
(``MedianFilterSize``), the estimate is updated only once per
``CqiPeriod`` (default 100 ms), and each sample is delayed by
``RxPsschDelay`` (default 4 ms) to represent reporting latency.  As in
the Ideal controller, MCS 0 is used in the absence of reception history
or when no sample has been received for ``StalenessTime``.  The
error model that maps the SINR estimate to an MCS is configurable
(``ErrorModel`` attribute) independently of the channel's actual error
model, allowing experiments in which OLLA must correct for a mismatched
model.  A ``SinrEstimate`` trace source reports the unfiltered and
filtered channel SINR, the offset, and the combined estimate at each
selection.

Because the offset is adjusted only by HARQ feedback, an offset low
enough that no MCS meets the target at any allocation width would stop
all transmissions to the destination, and with them the feedback that
could ever raise the offset again.  The controller recovers from this
condition: once its selections for a destination have continuously
returned no MCS for longer than ``OffsetRecoveryDelay`` (default
200 ms), the offset decays toward zero at ``OffsetDecayRate`` (default
2 dB/s; a value of 0 disables recovery) until a selection succeeds and
feedback resumes.

The Ideal and OLLA controllers support two further options.  With
``HarqAwareTarget`` enabled, ``TargetBler`` applies to the post-HARQ
effective BLER obtained by soft combining of up to the maximum number of
transmissions (RV sequence {0, 2, 3}), rather than to first-transmission
BLER.  With ``DynamicNumTx`` enabled, the controller selects numTx within
the caller's allocation width, walking numTx from 1 to the pool maximum
and choosing the smallest value whose highest safe MCS delivers the
requested TB size; the scheduler announces the selected numTx in place of
the pool maximum.  Together with the scheduler's narrowest-first width
sweep, this minimizes subchannels first, then transmissions.

Controllers that predict BLER consult an ``NrSlErrorModel``.  Two such
models are available, both derived from NIST sidelink link-level
simulations in band n14: ``NrSlStaticErrorModel``, based on an AWGN
(non-fading) channel, and ``NrSlEpaErrorModel``, based on an Extended
Pedestrian A (EPA) fading channel.  Both provide TBLER curves for the
soft combining of one through five transmissions of a transport block.

Sidelink HARQ
#############

Hybrid Automatic Repeat ReQuest (HARQ) for NR Sidelink provides improved
probability of transport block delivery at the expense of additional
transmissions on the channel.  HARQ combines forward error correction (FEC)
techniques with automatic repeat request (ARQ) retransmission techniques
using positive acknowledgments.

HARQ is used in 4G LTE and 5G NR, on both the uplink and downlink.  Additional
modes of operation are defined for NR sidelink.  HARQ is a somewhat
complicated process with elements located at different parts of the NR
stack.  Using typical terminology, a HARQ Entity manages a number of HARQ
Processes and Buffers that interact with the scheduler, MAC, and PHY layers.

Sidelink HARQ is mainly implemented in the following ``nr`` module source files:

- nr-sl-ue-mac.cc
- nr-sl-ue-mac-harq.cc

The following capabilities are implemented, following 3GPP TS 38.321, section
5.22.1.3:

- A sidelink HARQ entity with a configurable number of sidelink HARQ processes
  (1 to 16): the ``NrSlUeMac`` attribute ``MaxSidelinkProcess`` (default 16) sets
  the total, and ``MaxSidelinkProcessMultiplePdu`` (default 4) the number that
  SPS grants may use.  An SPS grant keeps the same HARQ process ID for all of
  its periods, as a process configured for multiple MAC PDUs, and the NDI is
  toggled for each new TB.

- Each sidelink process supports one transport block (TB), and a HARQ process
  ID is assigned to the MAC PDU, and the sidelink process is associated with
  a HARQ buffer.

- HARQ feedback can be enabled or disabled for unicast and groupcast.
  Broadcast has no HARQ feedback (TS 38.321 section 5.22.1.4.1); with HARQ
  enabled, broadcast uses blind retransmissions, which requires a resource
  pool without PSFCH (PSFCH period of zero).  Broadcast with HARQ enabled in
  a pool with PSFCH aborts the simulation.

- For groupcast, HARQ feedback uses negative-only acknowledgement (Option 1
  in TR 38.885; positive-negative acknowledgement is Option 2), which
  TS 38.321 section 5.22.1.4.1 selects when the upper layers do not provide a
  group size and member ID; the SCI format 2-A cast type indicator is '11'.
  The cast type of the ``SidelinkInfo`` must therefore be
  ``GroupcastNegativeOnly``.  A receiver sends a NACK for a TB that it has
  not decoded (which requires decoding of the SCI), and no feedback once the
  TB is decoded.  The transmitter treats a PSFCH reception occasion with no
  NACK as a positive acknowledgement (TS 38.213 section 16.3), which ends the
  transmission of the TB and, for a dynamic grant, frees its HARQ process.
  The occasion is evaluated two slots after the PSFCH slot, when a NACK sent
  in that slot would have reached the MAC.  As a consequence of the
  negative-only mode, a transmission whose SCI no group member decodes
  draws no NACK, and the transmitter concludes that the TB was received.

- Support of configuring a feedback channel (PSFCH) with a periodicity of
  one, two, or four sidelink slots.  The PSFCH can deliver HARQ feedback
  from a receiver to a sender using an idealized (i.e., no error model)
  channel.  The PSFCH logically occupies one symbol of a slot, but due to
  guard interval, three symbols for that slot become unusable for PSSCH.

- Support of MinTimeGapPsfch parameter of either two or three slots, to
  ensure that HARQ feedback is delayed due to notional processing delays.

- Scheduling support to ensure that constraints are met around scheduling
  future resources for HARQ retransmissions.

PSFCH slots
~~~~~~~~~~~

The pattern of slots that correspond to sidelink slots is established by
the TDD pattern establishing the UL slots, and the sidelink bitmap that
is overlaid on the UL slots.  PSFCH, if enabled, is present in every
one, two, or four sidelink slots.  If PSFCH periodicity is set to zero slots,
HARQ feedback will be disabled (although blind transmissions are still
possible if HARQ is enabled in the `SidelinkInfo` structure of the QoS rule).

A slot with PSFCH will consume three symbols; one for the PSFCH slot
itself, one for the AGC (which duplicates the PSFCH), and an additional
guard slot.  PSFCH is in the second-to-last sidelink symbol of the slot
(symbol 12 with the default of 14 sidelink symbols starting at symbol 0).

The scheduler needs to be aware of the SL pattern as well as of the
PSFCH pattern, to determine which slots are candidates for possible
retransmisssions, because the scheduler must allow for enough time
for a transmission of a transport block to be acknowledged before
attempting a HARQ retransmission.  Additionally, the receiver must
know the PSFCH pattern in order to schedule a feedback transmission.
In ns-3, the class ``NrSlCommResourcePool`` was extended with a
``SlotHasPsfch()`` method, complementing the ``IsSidelinkSlot()`` method,
to allow ns-3 models to determine whether any given slot
is a PSFCH-enabled slot.

Retransmission Scheduling Constraints
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

According to TS 38.321 section 5.22.1, when the scheduler must configure
a grant based on sensing and/or random selection, and when HARQ is
enabled and the bandwidth pool is configured for PSFCH, the scheduler
will select resources for the sidelink data such that the following
constraints are honored:

1. the packet delay budget is not exceeded,

2. the maximum number of transmissions is not exceeded,

3. the resources selected can be indicated by a prior SCI transmission (see
   ``IsReservationWindowSatisfied()``), and

4. the time gap between selected resources is at least as large as the
   minimum time gap between such resources.

The standard describes this minimum time gap as follows:

.. code-block:: shell

  -	a time gap between the end of the last symbol of a PSSCH transmission of the first resource and the start of the first symbol of the corresponding PSFCH reception determined by sl-MinTimeGapPSFCH and sl-PSFCH-Period for the pool of resources; and
  -	a time required for PSFCH reception and processing plus sidelink retransmission preparation including multiplexing of necessary physical channels and any TX-RX/RX-TX switching time.
  NOTE 4:	How to determine the time required for PSFCH reception and processing plus sidelink retransmission preparation is left to UE implementation.

This essentially means that the scheduler must ensure that there exists
enough time for HARQ feedback to be generated, sent back to the
transmitter, and processed, before the next retransmission must be prepared.
If HARQ feedback indicates that no further retransmissions are needed,
the future resources reserved for that sidelink data will go unused.
This is a lost sending opportunity but will reduce possible interference.
Additionally, note that the number of slots required to wait for
this minimum time gap depends on the specific TDD patterns of future
SL and PSFCH-enabled slots, and varies over time.
The ``NrSlUeMacSchedulerDefault`` scheduler class contains logic to
select slots for HARQ retransmissions subject to this scheduling
constraint.

The processing time is the ``NrSlUeMac`` attribute ``MinTimeGapProcessing``
(default 2 slots), counted from the PSFCH slot.  In the model, the PSFCH
reaches the transmitting MAC one slot after the PSFCH slot, and a
negative-only occasion with no NACK is treated as an ACK two slots after the
PSFCH slot, while the MAC prepares the transmissions of a slot at the start
of that slot.  With ``MinTimeGapProcessing`` below 2, a retransmission can
therefore be sent before the feedback for the previous transmission of the
TB is processed, so the transmitter may retransmit a TB that the receiver
has already acknowledged (an ACK for unicast, or no NACK for groupcast).

It is possible that HARQ feedback may be delayed due to an internal
collision on the receiver-- because the system is half-duplex, the receiver
must make a priority decision whether to transmit or receive on a given
PSFCH symbol.  It could be the case that the scheduler plans for a
given PSFCH to deliver feedback, but the receiver decides not to send it.
The current ns-3 model does not yet implement handling for such collisions,
but even if/when it is implemented, the penalty for deferring the sending
of HARQ feedback may be an unnecessary retransmission by the sender,
which should not be much of a concern.  With negative-only groupcast
acknowledgement, however, a NACK that is not sent ends the transmission of
the TB.

The SCI format 2A carries a one-bit new data indicator (NDI).  As specified
in TS 38.321 Section 5.22.1.3.1, the transmitter toggles the NDI for each
new TB that it sends to a destination on a sidelink process ID, compared
with the previous TB to that destination on that process ID, and all
retransmissions of a TB carry the same NDI.  The value is kept when the
process ID is released, and the first TB on a process ID carries an NDI of 1.
As specified in TS 38.321 Section 5.22.2.2.1, the receiver keeps the state
of each sidelink process per transmitting UE, destination ID, and process
ID.  A reception is a new TB if its NDI differs from that of the last
reception on the process, or if there was no previous reception, in which
case the receiver clears the soft-combining history of the process and its
indication that the TB has been decoded.  A retransmission of a TB that the
receiver has already decoded is not decoded again.  A reception whose SCI
format 2A could not be decoded, or that was dropped because of an RB
collision, does not change the state of the process.

If all transmissions of a TB are missed, the next TB on the process carries
the NDI of the last reception, so the NDI alone would take it for a
retransmission of the last TB, and the receiver would discard it if that TB
was decoded.  This happens, for instance, when one TB of an SPS grant is
missed, since the TBs of the grant use the same process ID.

In TS 38.321, once the TB of a receiving process is decoded, the process is
unoccupied (Section 5.22.2.2.2), but an unoccupied process can remain
associated with the sidelink identification information and process ID of its
TB until the UE allocates it to another TB (Section 5.22.2.2.1, NOTEs 1 and 2).
While the association lasts, a reception whose NDI has not been toggled is a
retransmission, and a retransmission of a decoded TB is not delivered.  When
the association ends is not specified; once it has ended, the handling of a TB
whose NDI has not been toggled is left to UE implementation (Section
5.22.2.2.1, NOTE 1a).

The model ends the association of a process when no further transmission of
its TB has been announced, and then takes a reception whose NDI has not been
toggled for a new TB.  It uses the resource reservations of SCI format 1-A to
tell.  Every transmission carries an SCI format 1-A, which indicates at least
the next transmission of its TB, while the first transmission of a TB is not
indicated by any prior SCI.  A reception whose NDI has not been toggled is
therefore taken for a retransmission only if an SCI format 1-A of a prior
transmission of the same transmitting UE indicated its resource; otherwise it
is a new TB.

The model applies this rule also when the TB of the process has not been
decoded, so that the process is still occupied.  There, TS 38.321 would take
the reception for a retransmission and combine it with the soft buffer of a
different TB, which cannot be decoded correctly; the model instead flushes the
soft buffer and starts a new TB.  This is a deviation from the standard.

Two cases can still be misclassified:

- If a TB was decoded, and the SCI format 1-A of every prior transmission
  that indicated a later transmission was missed, but that transmission and
  its own SCI format 1-A are received, the later transmission is taken for a
  new TB and decoded and delivered again.  This needs the loss of
  ``sl-MaxNumPerReserve`` - 1 consecutive SCIs (one SCI if
  ``sl-MaxNumPerReserve`` is 2).  RLC UM discards the duplicate, since its
  sequence number is below the receive state variable VR(UR).
- The receiver records which resources an SCI indicated per transmitting
  UE, not per process.  Suppose the first transmission of a TB is sent in a
  resource that an SCI of another TB indicated (for instance, after HARQ
  feedback ends the other TB early and the resource is selected again).  If
  the receiver missed all transmissions of the previous TB on the process of
  the new TB, the NDI of the new TB equals that of the last TB received on
  the process, and the new TB is taken for a retransmission of that TB.

The scheduler marks the first transmission of each TB in the ``ndi`` field
of ``SlGrantResource``; this marker is not the NDI sent in the SCI format 2A.
The ``SlPsschScheduling`` trace of ``NrSlUeMac`` reports both, in the
``firstTx`` and ``ndi`` fields of ``SlPsschUeMacStatParameters``, and the
``ndi`` field of the ``RxPsschTraceUe`` trace of ``NrSlSpectrumPhy`` reports
the NDI received.

A receiving UE sends HARQ feedback for a TB only if the SCI format 2A of
the TB requests it and the receiver decoded the SCI format 2A.  A receiver
that did not decode the SCI format 2A stays silent; this includes a data
decoding failure attributed to an SCI format 2A failure (see the
``DisableSci2ErrorModel`` attribute of ``NrSlSpectrumPhy``) and a TB dropped
because of an RB collision (see the ``DropTbOnRbOnCollision`` attribute).
Otherwise, the receiver sends a NACK if it could not decode the TB, and an
ACK if it decoded it.  A retransmission of a TB that the receiver has
already decoded, which occurs when the ACK of an earlier transmission did
not reach the transmitter, is ACKed again so that the transmitter can stop
retransmitting it, but it is not delivered again to the upper layers.

HARQ RLF Detection
~~~~~~~~~~~~~~~~~~
The HARQ-based sidelink radio link failure (RLF) detection procedure is based
on Section 5.22.1.3.3 of 3GPP TS 38.321 [TS38321]_.  It uses the parameter
sl-maxNumConsecutiveDTX, configured by the ``NrSlUeMac`` attribute
``SlMaxNumConsecutiveDtx`` with the values 1, 2, 3, 4, 6, 8, 16, or 32 (the
default of 0 disables the procedure), and the variable numConsecutiveDTX,
which the MAC maintains per unicast destination L2 ID.  Setting the attribute
re-initializes numConsecutiveDTX to zero for all destinations.

The procedure applies to PC5 unicast transmissions with HARQ feedback
enabled, in a resource pool with PSFCH.  Each such PSSCH transmission, initial
or retransmission, has a PSFCH reception occasion: the first PSFCH slot at
least ``MinTimeGapPsfch`` slots after the transmission, which is where the
receiver sends its feedback.  Transmissions of the same HARQ process whose
feedback falls in the same PSFCH slot share one occasion, because the
receiver sends one feedback for them.  When HARQ feedback (ACK or NACK) for
the destination and HARQ process reaches the MAC, the pending occasions that
it answers are removed and numConsecutiveDTX is re-initialized to zero.  The
feedback carries the 16 least significant bits of the destination L2 ID (from
the SCI format 2A), so the destination is matched on them.  Because the PHY
delivers PSFCH to the MAC one slot after its reception, an occasion in slot
:math:`s` is evaluated at slot :math:`s+2`; if no feedback has answered it,
the PSFCH reception is absent (DTX) and numConsecutiveDTX is incremented.
The feedback may be absent because the PSFCH was not received, or because
the receiver did not send it (for example, after an SCI-2 decoding failure or
an RB collision).

When numConsecutiveDTX reaches sl-maxNumConsecutiveDTX, the MAC indicates
HARQ-based sidelink RLF to the RRC, which notifies the sidelink service
(ProSe) if one is configured, and fires the ``NrSlUeMac::SlHarqRlf`` trace
source with the destination L2 ID.  The MAC then clears numConsecutiveDTX and
the pending occasions of the destination.  The state of a destination is also
cleared when its last logical channel is removed.

The MAC has no knowledge of the link status at the upper layers.  If the
upper layers keep the logical channels of a link in the RELEASING state, its
grants are still served and numConsecutiveDTX is still maintained, so RLF
may be indicated again for the same destination.

.. _NrSidelinkHarqReferences:

Sidelink HARQ References
~~~~~~~~~~~~~~~~~~~~~~~~

The sidelink HARQ operation is mostly specified in Section
5.22.1.3 of the MAC layer specification 3GPP TS 38.321 [TS38321]_.
Aspects of the |ns3| HARQ implementation are described in [Ali21]_.  Aspects
of the |ns3| NR error model and strategy for combining multiple transmissions
at the physical layer are described in [Lag20]_.

.. [Ali21] Z. Ali, S. Lagén, L. Giupponi and R. Rouil, "3GPP NR V2X Mode 2: Overview, Models and System-Level Evaluation," in IEEE Access, vol. 9, pp. 89554-89579, 2021

.. [Lag20] S. Lagen, K. Wanuga, H. Elkotby, S. Goyal, N. Patriciello and L. Giupponi, "New Radio Physical Layer Abstraction for System-Level Simulations of 5G Networks," ICC 2020 - 2020 IEEE International Conference on Communications (ICC), 2020, pp. 1-7.

.. [TS38321] 3GPP TS 38.321, TSG RAN; NR; Medium Access Control (MAC) Protocol Specification, Release 17, v17.0.0, Mar. 2022.


MAC receiving procedure
#######################

The UE's ``MAC`` layer, upon receiving the PSSCH packet burst from the ``PHY``,
first retrieves the 2nd-stage-SCI to read the source Layer-2 ID and the
destination Layer-2 ID of the received packet. As mentioned in section :ref:`sec-pdcp`,
these identifiers are used to map the received packet to its logical channel.
If a bearer for the received packet is already established, the data packet is
forwarded to the upper layers. Otherwise, the ``MAC`` asks the ``RRC`` to
establish the bearer for the reception. Once this is done, the packet is forwarded
to the upper layers.

The SCI format 2-A carries 8 bits of the source Layer-2 ID and 16 bits of the
destination Layer-2 ID.  The remaining bits, which the specification places in
the SL-SCH MAC subheader, are not conveyed in this model, so the receiver takes
the SCI fields as the full identifiers.  The model therefore supports source
Layer-2 IDs up to 255 and destination Layer-2 IDs up to 65535, and aborts on a
larger value.  Because the helper derives the source Layer-2 ID from the IMSI,
the IMSI of a sidelink UE must not exceed 255.

Sidelink PHY
============
Similarly to the ``MAC`` layer, the ``PHY`` functionality can also be divided
into transmitting and receiving procedures. In the following, we describe them
in detail.

PHY transmitting procedure
##########################
The 5G-LENA simulator accurately models (as per the standard) the
numerology-dependent slot and OFDM symbol granularity. The state-machine of the
``PHY`` layer is mainly determined by the definition of the concept of start slot
event and variable TTI. When the start slot event is triggered, the processing
follows a logical order that involves the MAC and then the scheduler, before
returning the control to the PHY. For sidelink, once the control gets back to the
``PHY``, the PHY checks if the ``MAC`` has provided an allocation for the current
slot. This allocation further consists of variable TTI allocations. The
variable TTI means that the number of allocated symbols to physical sidelink
channels (i.e., PSCCH and PSSCH) is variable, based on the sidelink configuration.
Upon finding the allocation for the slot, the ``PHY`` layer transmits PSCCH and
PSSCH PDU on their respective symbols whose duration depend on the configured
numerology and CP.

The PSSCH spreads the UE transmit power over its RBs. Following TS 38.213 clause
16.2.2, the PSCCH is transmitted with the power spectral density of its PSSCH,
i.e., with the PSSCH power scaled by the ratio of the PSCCH RBs to the RBs of the
PSCCH-PSSCH transmission. In the specification, the PSSCH also occupies the RBs
not used by the PSCCH in the PSCCH symbols, with the rest of the power (TS 38.213
clause 16.2.1). The model does not transmit that part, so it underestimates the
interference in the PSCCH symbols. The PSFCH is transmitted with the full UE
transmit power over its RB; the PSFCH power control of TS 38.213 clause 16.2.3
is not modelled.

PHY receiving procedure
#######################

To receive the sidelink transmissions, one of the key enhancements of the ``PHY``
is the introduction of the ability to handle collisions/interference, also
introduced in [nist-d2d]_. The interference model available in the 5G-LENA
simulator was designed for a typical cellular communication. Its design assumes
that a UE is interested in transmitting or receiving only from its serving gNB,
and assumes no interference from the UEs served by the same gNB. Transmissions
from other gNBs/UEs are simply considered as interference. In case of sidelink,
especially in broadcast or groupcast, a UE is interested in transmitting to or
receiving from multiple surrounding UEs. In this context, UEs in out-of-coverage
scenarios or "UE-selected" mode can select the same (or overlapping) resources
because the allocation is uncoordinated. Therefore, to determine which packet
will be successfully decoded, the new implementation keeps track of the SINR
values for each sidelink transmission.

As described earlier, currently our model supports the transmission and reception
of timely multiplexed PSCCH and PSSCH. Thus, the ``PHY`` first receives signal(s)
(i.e., 1st-stage-SCI) transmitted over PSCCH. This signal is used for two purposes:
1) to measure the RSRP required for the sensing-based resource selection,
2) to retrieve the information about the possible PSSCH transmission and retransmissions.
The RSRP is computed using the 3 Resource Elements (REs) per RBs, carrying the
1st-stage-SCI, since the simulator does not explicitly include PSCCH DMRS. Moreover,
for the sensing-based resource selection, the ``PHY`` measures the RSRP of each
correctly decoded 1st-stage-SCI, from all the surrounding UEs. On the other hand,
after computing the RSRP, if it is from the transmitter of interest, it reads
the information encoded in the 1st-stage-SCI to receive the PSSCH transmission
and its possible retransmissions.  Every PSSCH transmission carries its own
1st-stage-SCI, so a retransmission is usually expected both from the SCI of a
prior transmission and from its own SCI; the ``PHY`` keeps one expected TB for
it.  A retransmission indicated by a prior SCI is received even if its own SCI
is not decoded.


The reception of PSCCH (1st-stage-SCI), 2nd-stage-SCI and PSSCH is decided by the
sidelink error model configured in ``NrSlSpectrumPhy`` (static AWGN by default, or
EPA), described in the Sidelink error models section.  The SCIs are decoded
with MCS 0, and the PSSCH with the MCS of the transmission from MCS table 1.

L1 measurements can also be enabled to be collected by the PHY for both the
SD-RSRP and SL-RSRP. The SD-RSRP is an RSRP measurement based on a received
discovery message, while the SL-RSRP is an RSRP measurement based on any other
received PC5 message. These measurements are used by the RRC to perform L3
filtering

Sidelink channel models
=======================
TR 37.885 [TR37885]_ defines the system-level evaluation methodology for 5G V2X use
cases, including the description and modeling of scenarios, deployment, mobility,
antenna, traffic, and channel models. For channel modeling, TR 37.885 extends the
geometry-based stochastic channel modeling framework introduced in TR 38.901 [TR38901]_
for typical cellular communications, by adding the possibility to model wireless
channel in vehicular environments and sidelink communications in which both the
transmitter and the receiver are in motion.


Two key scenarios are used for NR V2X evaluation:

  #. Urban grid, which targets urban environments with a grid of buildings and
     roads with four lanes (two in each direction) between the buildings, and

  #. Highway, which targets highway environments with a highway composed of a
     total of six lanes, considering three lanes in each opposite direction.

For each scenario, TR 37.885 specifies new channel condition models, propagation
models, and fast fading parameters capturing the characteristics of each environment.

The ns-3 channel and antenna models for both V2X Urban grid and Highway scenarios,
as defined in the standard [v2x-channel-ns-3]_, are built on the TR 38.901-based
framework around the ThreeGppChannelModel and ThreeGppPropagationModel.  The
``NrChannelHelper`` configures them by scenario name.  The sidelink error models
account for small-scale fading themselves (none for the static model, EPA fading
for the EPA model), so they are meant to be used without the ``ThreeGpp`` fast
fading model.  The V2X examples therefore use the TR 37.885 channel condition
and path loss models (shadowing is optional), initialize only the propagation
part of the channel, and decode with the static error model, as in the
following lines, adapted from ``cttc-nr-v2x-demo-simple``:

.. code-block:: cpp

    Ptr<NrChannelHelper> channelHelper = CreateObject<NrChannelHelper>();
    channelHelper->ConfigureFactories("V2V-Highway", "Default", "ThreeGpp");
    channelHelper->SetChannelConditionModelAttribute("UpdatePeriod", TimeValue(MilliSeconds(0)));
    channelHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(false));
    // INIT_PROPAGATION: path loss and channel condition only, no fast fading
    channelHelper->AssignChannelsToBands({bandSl}, NrChannelHelper::INIT_PROPAGATION);
    ...
    nrSlHelper->SetSlErrorModelTypeId(NrSlStaticErrorModel::GetTypeId());

The channel can also be built directly, without the ``NrChannelHelper``, as
exemplified below:

.. code-block:: cpp

    auto nrSlHelper = CreateObject<NrSlHelper>();
    // Basic channel with V2V urban propagation loss model from TR 37.885
    auto channel = CreateObject<SingleModelSpectrumChannel>();
    auto lossModel = CreateObject<ThreeGppV2vUrbanPropagationLossModel>();
    lossModel->SetAttribute("ShadowingEnabled", BooleanValue(false));
    auto channelCondition = CreateObject<AlwaysLosChannelConditionModel>();
    lossModel->SetChannelConditionModel(channelCondition);
    lossModel->SetFrequency(centralFrequencyBandSl);
    channel->AddPropagationLossModel(lossModel);
    // The sidelink fast fading error model is installed in the NrSlSpectrumPhy
    // and needs to be configured separately from the above loss model.
    // The default is a static channel, but the NrSlEpaErrorModel may also be
    // configured for a fading channel
    nrSlHelper->SetSlErrorModelTypeId(NrSlStaticErrorModel::GetTypeId());
    // additional configuration of bandwidth part and other PHY elements ...


V2X KPI management framework
============================
For the sake of computing KPIs for the NR V2X simulations, we have developed a
KPI Management framework, which is comprised on several APIs that can be
categorized as follows:

 #. The APIs responsible of listening to the specific ns-3 traces and store the
    information in a SQLITE database in the form of tables.

 #. The APIs responsible to read the SQLITE tables written by the category-1
    APIs, and compute V2X specific KPIs. These KPIs are then stored
    in the same database by creating new tables specific to each KPI.

The table :ref:`tab-nr-v2x-kpis` lists all these APIs and their functionalities.

.. tabularcolumns:: |p{4.5cm}|c|p{8cm}|

.. _tab-nr-v2x-kpis:

.. table:: V2X KPI management framework APIs
   :class: longtable

   +--------------------------+----------+-----------------------------------------------------------------------------------+
   | Class Name               | Category | Functionalities                                                                   |
   +--------------------------+----------+-----------------------------------------------------------------------------------+
   | UeMacPscchTxOutputStats  |     1    | Listens and stores the                                                            |
   |                          |          | SlPscchScheduling trace of NrUeMac                                                |
   |                          |          | into a database.                                                                  |
   +--------------------------+----------+-----------------------------------------------------------------------------------+
   | UeMacPsschTxOutputStats  |     1    | Listens and stores the                                                            |
   |                          |          | SlPsschScheduling trace of NrUeMac                                                |
   |                          |          | into a database.                                                                  |
   +--------------------------+----------+-----------------------------------------------------------------------------------+
   | UePhyPscchRxOutputStats  |     1    | Listens and stores the                                                            |
   |                          |          | RxPscchTraceUe trace of NrSpectrumPhy                                             |
   |                          |          | into a database.                                                                  |
   +--------------------------+----------+-----------------------------------------------------------------------------------+
   | UePhyPsschRxOutputStats  |     1    | Listens and stores the                                                            |
   |                          |          | RxPsschTraceUe trace of NrSpectrumPhy                                             |
   |                          |          | into a database.                                                                  |
   +--------------------------+----------+-----------------------------------------------------------------------------------+
   | UeRlcRxOutputStats       |     1    | Listens and stores the                                                            |
   |                          |          | RxRlcPduWithTxRnti trace of NrUeMac                                               |
   |                          |          | into a database.                                                                  |
   +--------------------------+----------+-----------------------------------------------------------------------------------+
   | UeToUePktTxRxOutputStats |     1    | Listen and store the application level                                            |
   |                          |          | traces of type TxWithSeqTsSize and RxWithSeqTsSize                                |
   |                          |          | into a database.                                                                  |
   +--------------------------+----------+-----------------------------------------------------------------------------------+
   | V2xKpi                   |     2    | This class reads the specific tables of a                                         |
   |                          |          | given DB written by category 1 APIs to compute                                    |
   |                          |          | the following V2X KPIs:                                                           |
   |                          |          |                                                                                   |
   |                          |          |  - Average Packet Inter-Reception (PIR) (range-based and not range based)         |
   |                          |          |                                                                                   |
   |                          |          |  - Average Average Packet Reception Ratio (PRR) (range-based and not range based) |
   |                          |          |                                                                                   |
   |                          |          |  - Throughput                                                                     |
   |                          |          |                                                                                   |
   |                          |          |  - Simultaneous PSSCH Transmissions                                               |
   |                          |          |                                                                                   |
   |                          |          |  - PSSCH TB RX stats                                                              |
   +--------------------------+----------+-----------------------------------------------------------------------------------+



Sidelink error models
=====================

Two small scale error models, outside of the TR 38.901 and CTTC frameworks, are available for
sidelink simulations, and are based on link simulations conducted by the NIST Sidelink Link
Level Simulator (NIST LLS) [nist-lls]_.  The models do not implement small scale tapped delay
lines (TDL) or cluster delay lines (CDL) but instead are interpolated curves relating normalized
received Signal to Noise Ratio (SNR) to transport block error rate (TBLER).  Two models
are available:  a static or AWGN model (where the TBLER is a function of the modulation
and coding and the assumed thermal noise at the receiver), and an Enhanced Pedestrian A
(EPA) small scale fading model, available in the NIST LLS.  While not a 5G model, the EPA
model is similar to the 5G CDL-A model, in that both model Urban Micro (UMi) pedestrian mobility,
with comparable power delay profiles and Doppler alignment.

The main features of the sidelink error model are described in [nist-error-model]_.  When
the ``NrSlSpectrumPhy`` attempts to decode a transport block, it calculates the TBLER based
on the received SNR, received signal bandwidth, numerology, MCS, and history of previous
decoding attempts of the transport block (if any).  It then draws a random variate and
compares the value against the error model's provided TBLER to determine if the transport
block can be decoded or not.  The model does not implement any spatial consistency or
temporal consistency features; every decoding event is independent.

Static error model
##################

The static (AWGN) error model (``NrSlStaticErrorModel``) uses direct interpolation and
extrapolation of the link simulation data points to calculate TBLER for SNR values not
present in the link simulation data.  The AWGN waterfall curves are very steep
(near step functions), so a simple linear interpolation in linear SNR above a threshold
TBLER, with log-linear extrapolation below the threshold, is sufficient.  The measured
AWGN curves fall by a decade of TBLER within 0.39 dB (median) to 0.88 dB (maximum),
compared with the 0.2 dB SNR sampling grid, which bounds the table interpolation error
below 0.05 dB; a parametric erfc fit of the same curves deviates from the data by up
to 0.13 dB, so the tables are interpolated directly rather than fit.  The static
model has one set of tables per number of transmissions (Ntx 1-5) and is insensitive
to numerology.  It does not perform any interpolation across signal bandwidth (number
of resource blocks).

EPA error model
###############

The EPA error model (``NrSlEpaErrorModel``) uses a complementary error function (erfc)
curve to model the TBLER waterfall for each MCS value.  The TBLER is computed as:

.. math::

   \text{TBLER} = \frac{1}{2} \operatorname{erfc}\!\left(\frac{\text{SNR} - \mu}{\sigma\sqrt{2}}\right)

where :math:`\mu` (midpoint) and :math:`\sigma` (spread) are parameters fit offline to
the NIST LLS data in the TBLER range [0.01, 1.0] for each combination of MCS, numerology,
number of transmissions, and number of resource blocks.  The fit minimizes the squared
error between :math:`\log_{10}` of the model and :math:`\log_{10}` of the data, so that
the multiple decades of TBLER in the fit window contribute comparably.  Each curve is
fit independently; no cross-MCS smoothing or ordering correction is applied.  The erfc
curve provides a smooth, physically motivated waterfall shape that smooths the Monte
Carlo noise in the fading-channel data and extends reliably into the tail (TBLER < 0.01)
where the raw link simulation data becomes noisy due to limited error counts.

The EPA model maintains separate erfc parameter tables for two resource block (RB)
anchor points: 10 RBs (one subchannel) and either 50 RBs (numerology 0) or 20 RBs
(numerology 1).  For signal bandwidths between the anchor points, the model evaluates
the erfc curve independently at each anchor and then interpolates the resulting TBLER
values in log(TBLER) space using a log-linear weight:

.. math::

   w = \frac{\log(N_{\text{RB}}) - \log(N_{\text{RB,min}})}{\log(N_{\text{RB,max}}) - \log(N_{\text{RB,min}})}

For signal bandwidths beyond the larger anchor point (extrapolation, *w* > 1), the same
formula is applied.  This extrapolation slightly overestimates diversity gain at large
RB counts but is stable across all MCS values.

TBLER is not necessarily non-decreasing with MCS index at a fixed SNR.  The link
simulation data contains TBLER inversions at the modulation order boundaries (QPSK to
16QAM at MCS 9/10, and 16QAM to 64QAM at MCS 16/17) when HARQ combining is in effect
(Ntx >= 2): the adjacent MCS on either side of a boundary have nearly equal spectral
efficiency, and the higher modulation order achieves it with a lower code rate, whose
larger redundancy gains more from soft combining.  In the reference data, for example,
MCS 10 requires 2 to 3.6 dB less SNR than MCS 9 at TBLER 0.1 for Ntx >= 2, and the gap
widens with Ntx.  The model reproduces these inversions, and consumers of
``GetTbler()`` must not assume monotonicity in MCS; see the Adaptive MCS control
section for MCS selection logic that does not assume it.  The primary use case
for this model is 10 MHz of bandwidth, where the number of RBs does not exceed the
anchor range.

For retransmissions (HARQ), the model averages the current SNR with the SNRs from
previous decoding attempts and looks up the TBLER from tables corresponding to the
total number of transmissions (Ntx 2-5).  Each Ntx value has its own set of erfc
parameters, reflecting the soft combining gain from retransmissions.  The average
is the arithmetic mean of the per-transmission SNRs in the linear (non-decibel)
domain; the static model shares this combining through the common base class
``NrSlErrorModel``.  The rationale is as follows.  The reference curves were
measured with equal SNR on all transmissions and a receiver that soft-combines
them.  Under a Chase combining approximation [chase-1985]_ [frenger-2001]_, the
receiver performs maximal-ratio combining of the transmissions, so the SNR after
combining is the sum of the per-transmission linear SNRs [brennan-1959]_; the
linear mean is therefore the equal-SNR operating point that preserves the
combined SNR, and the curve for the corresponding number of transmissions can be
evaluated at that point.  Sidelink retransmissions use incremental redundancy, for which each transmission
contributes coded information rather than only energy; Cheng analyzes the coding
performance of incremental-redundancy HARQ in these terms [cheng-2006]_.  For
coded modulation, mutual-information-based effective SNR mapping is a widely used
link-to-system abstraction; Brueninghaus et al. found that a modulation-aware
mutual information metric gave preferable error prediction under the conditions
they evaluated [brueninghaus-2005]_, and the ns-3 LTE module uses an MIESM-based
PHY error model with IR-HARQ [mezzavilla-2012]_.  At low SNR, mutual information
is approximately linear in SNR, so linear SNR averaging tracks mutual information
accumulation to first order.  For a fixed modulation and equal resource weighting,
finite-alphabet mutual information is concave in linear SNR.  Therefore, replacing
the average of per-transmission mutual information values by the mutual
information evaluated at the average SNR overestimates the effective information,
with the gap generally growing as the per-transmission SNRs become more dispersed.
The size of the resulting TBLER error depends on the MCS and redundancy versions.
We expect the practical impact to be limited, because a transmission strong
enough for this discrepancy to matter will usually decode on its own; this has
not been quantified, and the margin is smallest for the highest code rates.

The per-Ntx reference curves are unconditional error probabilities: the link
simulator transmits every transport block Ntx times and counts a failure only
when none of the decoding attempts succeeds, so the curve for n transmissions
gives the joint probability Pr(E1, ..., En) that all n attempts fail, where Ei
is the event that the i-th decoding attempt fails.  The system simulation,
however, only attempts to decode a retransmission when all previous attempts
have failed, and the PHY draws an independent uniform random variable against
the returned TBLER for each attempt.  ``GetTbler()`` must therefore return the
probability that the current attempt fails conditioned on the previous
failures, which follows from the definition of conditional probability as the
quotient

.. math::

   \Pr(E_n | E_1, \ldots, E_{n-1}) =
   \frac{\Pr(E_1, \ldots, E_n)}{\Pr(E_1, \ldots, E_{n-1})}

i.e., the curve for n transmissions evaluated at the combined SNR of all n
transmissions, divided by the curve for n-1 transmissions evaluated at the
combined SNR of the previous n-1 transmissions.  Both error models store the
unconditional curves and form this quotient at runtime (shared through the
base class); the product of the conditional values returned across successive
attempts then reproduces the unconditional reference curve, so the residual
TBLER after n transmissions in the system simulation matches the link
simulation.  The quotient is clamped to at most 1, since independently
measured or fitted curves for adjacent numbers of transmissions can cross
slightly where both are near 1 (the generator script checks that such
crossings do not intrude into the operative BLER range; see below).  Because
the reference data covers at most five transmissions, the five-transmission
curve is reused beyond that, and the conditional error probability of the
sixth and later attempts approaches 1 at unchanged SNR (no additional
combining gain is modeled).  If none of the previous attempts carried
redundancy version 0 or 3, they could not be decoded and failed with
probability 1, so the divisor is 1 and the conditional value is the curve for
n transmissions itself.  The unconditional TBLER after n equal-SNR
transmissions is available through ``GetUnconditionalTbler()``, which composes
the per-attempt conditional values; it is used for model validation and curve
plotting.

The combining gain of each successive transmission is not uniform, and users
inspecting per-attempt behavior should not mistake the pattern for a data or
model defect.  The LLS generated the reference curves with the standard
redundancy version sequence {0, 2, 3, 1}, in which the transmissions
alternate in self-decodability: attempts 1, 3, and 5 (RV 0, RV 3, and RV 0
again) deliver the systematic bits, while attempts 2 and 4 (RV 2 and RV 1)
deliver only parity.  For a fading channel this alternation is amplified by
the conditioning described above: a transport block that has failed its
previous attempts typically had the copies carrying its systematic bits
faded, and a parity-only retransmission adds only coding gain on top of the
degraded systematic information, while a systematic-bearing retransmission
with a fresh fading realization can decode nearly on its own.  In the EPA
reference data at MCS 8 (SCS 15, 10 RB), for example, the third transmission
improves the SNR required for TBLER 0.1 by 4.9 dB, the fourth by only
0.5 dB, and the fifth by 2.0 dB; the weak fourth transmission spans MCS 6-9,
where the QPSK code rates (0.44-0.66) make the RV 1 window overlap almost
entirely with bits already received, and diminishes at MCS 10 and above, where
each transmission covers a smaller fraction of the circular buffer and RV 1
again carries new bits.  Expressed as conditional probabilities, the error
probability of the second and fourth attempts therefore remains close to 1
over much of the SNR range at these MCS: those attempts rarely rescue a
transport block that the preceding attempts could not decode.

Both error models also provide SCI-2 error rates via ``GetSci2ErrorRate()``, based on
separate link simulation data tables measured with a single transmission and a 10 RB
allocation (``GetSci1ErrorRate()`` currently reuses the SCI-2 tables for SCI-1).  Unlike
the transport block curves, the SCI-2 reference curves are per-attempt error rates
rather than joint probabilities over Ntx transmissions: the link simulator counts every
SCI-2 CRC failure and divides by the total number of SCI-2 transmissions.  Because
SCI-2 is not soft-combined across retransmissions, each decoding attempt is
independent, so the conditional quotient described above does not apply and the
single-transmission tables are valid for any number of transmissions; the runtime
interpolates them directly at each attempt.  A link simulation of the static channel
with five transmissions reproduces the single-transmission SCI-2 curve, confirming
this counting convention.

The transport block reference curves were themselves measured with SCI-2A decoding
active in the link simulator: a transport block whose SCI-2A failed is counted there
as a transport block failure, so SCI-2A losses are already embedded in the data TBLER
curves and are not separable from them [nist-error-model]_.  Evaluating an explicit
SCI-2A decoding stage at reception on top of those curves therefore counts such
losses twice.  The ``DisableSci2ErrorModel`` attribute of
``NrSlSpectrumPhy`` (default true) therefore skips the explicit stage: the SCI-2A
error rate is still computed and traced, but no random variate is drawn against it,
and the stage itself never fails a reception (losses from colliding allocations are
still modeled).  The SCI-2A error rate does, however, still shape HARQ feedback:
the uniform draw that decides a data decode failure also classifies its cause, and
a failure attributed to an SCI-2A miss (a subset of the data failures, of
per-attempt probability equal to the SCI-2A error rate, clamped to the data TBLER)
is counted as an SCI-2A decode failure and produces no PSFCH feedback, since a
receiver that misses the SCI-2A does not know that a transport block was addressed
to it.  The attempt still enters the soft-combining history, which the reference
curves assume.  A system-level validation campaign (level 4 in
:ref:`NrSlErrorModelValidation`) confirms this counting: with the explicit
stage disabled, the residual TBLER measured after 2 to 5 transmissions of the static
MCS 0 configuration reproduces the link simulation joint curves within Monte Carlo
noise, while enabling the stage adds a measured 0.24 dB to 1.0 dB of conservatism,
growing with the number of transmissions.  Setting the attribute
to false is appropriate only for reference data in which SCI-2A failures are not
embedded in the transport block curves; note also that the MCS controllers (see the
Adaptive MCS control section) predict from the data TBLER curves alone, so
re-enabling the explicit stage leaves their predictions blind to the additional
SCI-2A loss.

The SCI-2 curves are themselves an approximation: SCI-2 is polar coded [TS38212]_, but
the link simulator supports only LDPC coding, so the reference curves model SCI-2 as a
small QPSK LDPC code block.

The tables are also measured only at a 10 RB allocation.  The SCI-2 resource elements
occupy a portion of the scheduled PSSCH bandwidth, so a wider allocation can spread
them across more of the frequency response.  This has no effect on the static (AWGN)
model, but for the frequency-selective EPA channel, link simulation data for a 20 RB
allocation (SCS 30, MCS 1; not included in the data directory) shows the per-attempt
SCI-2 curve improving by roughly 1.5 dB at BLER 0.1 and 2.4 dB at BLER 0.01 relative
to the 10 RB tables.  The current tables are therefore probably pessimistic by a
couple of dB for wider EPA allocations; extending the EPA model with RB-dependent
SCI-2 tables, analogous to the PSSCH anchor points, is left for further study.

The SCI-2 tables also inherit the SNR sampling grid of the transport block
measurements at each MCS, and that grid follows the transport block waterfall.  At
MCS 17 and above the grid contains no samples between about -15.6 dB and +9.4 dB:
the transport block waterfall at these MCS lies above +9 dB, where the SCI-2A error
rate is already below the interpolation threshold (the ``Threshold`` attribute,
default 0.01), so after threshold filtering the all-failure sample at -15.6 dB is
the only remaining point.  When fewer than two points survive the filtering, the
interpolation falls back to the unfiltered table, producing a coarse ramp from 1 to
0 across the gap; MCS 16 is similarly affected, with above-threshold samples only
in the near-1 BLER region.  The SCI-2A waterfall at these MCS lies entirely inside
the unsampled span, so SCI-2A error rates queried there are interpolation artifacts
rather than measurements; under the default single-count setting described above,
they affect only the traced values.

The link simulation reference curves for both models can be generated by storing
the CSV files in ``contrib/nr/model/sidelink/error-model-data/`` (see the
README.md file in that directory), and the data tables in the error
model data headers (``nr-sl-epa-error-model-data.h`` and
``nr-sl-static-error-model-data.h``) are generated from them by
``contrib/nr/utils/sidelink/generate-error-model-data.py`` (fitting the erfc
parameters for the EPA model, and copying the curves verbatim for the static model).
As described above, at runtime ``GetTbler()`` divides the TBLER curve for n
transmissions by the curve for n-1 transmissions to obtain the conditional
error probability of the n-th decoding attempt.  This division is only
meaningful if the curve for n transmissions lies at or below the curve for
n-1 transmissions (an additional transmission cannot make decoding less
likely to succeed, so the quotient should not exceed 1).  Measured curves
contain Monte Carlo noise, and the EPA erfc parameters are fit to each curve
independently, so this ordering is not guaranteed at every SNR; where it is
violated, the runtime clamps the quotient to 1.  The clamp is silent, so the
generator additionally checks each pair of adjacent-Ntx curves at generation
time and warns if the curve for n transmissions exceeds the curve for n-1
transmissions within the BLER range where the model operates.  Small
violations outside this range are expected and not reported: near saturation
(BLER close to 1, where both curves flatten and measurement or fitting noise
dominates) and below the extrapolation limit (where the runtime returns zero
anyway).  A warning within the operative range indicates a problem with the
fit or the reference data that the runtime clamp would otherwise hide.
The README file in the data directory documents the file format and data provenance.

.. _NrSlErrorModelValidation:

Validation of the sidelink error models
#######################################

The error models are validated against the link-level simulation (LLS) data from
which they were derived, at four levels:

1. The raw LLS data is plotted (the reference).
2. The runtime curves, reconstructed in Python from the parameter tables in
   the model source, are plotted over the LLS data, which shows the fit
   residuals without running ns-3.
3. The curves are generated through the C++ error model API with
   ``nr-sl-error-model-example``, which exercises the lookup, interpolation
   and HARQ composition of the runtime model.
4. Full two-UE simulations are run with ``nr-sl-error-model-sweep`` at each
   LLS SNR point, and the measured TBLER after the configured number of
   blind transmissions is compared with the LLS value.  This level exercises
   the receive path (blind retransmissions, HARQ combining and the SCI
   decoding stages) that the other levels do not reach, and its results
   include Monte Carlo noise.

Below the ``Threshold`` attribute (TBLER 0.01 by default), the runtime models
deliberately extrapolate instead of using the LLS points, which rest on few
error events.  At level 4, points below the threshold are therefore compared
with the TBLER computed through the C++ error model API instead of the LLS value.

The Python programs that generate the model data and perform the validation are
in ``contrib/nr/utils/sidelink/``:

.. list-table:: Sidelink error model programs
   :header-rows: 1
   :widths: 32 10 16 42

   * - Program
     - Level
     - Requires ns-3 build
     - Purpose
   * - ``generate-error-model-data.py``
     - (none)
     - No
     - Generates the error model data headers from the LLS CSV files: fits the
       erfc parameters of the EPA model, and copies the curves of the static model
   * - ``plot-lls-raw-data.py``
     - 1
     - No
     - Plots the raw LLS curves, and reports the configurations in which TBLER
       is not monotonic in MCS
   * - ``plot-lls-vs-runtime.py``
     - 2
     - No
     - Plots the LLS data of one configuration, with the fitted curves
       overlaid for the EPA model
   * - ``plot-all-lls-vs-runtime.py``
     - 2
     - No
     - Runs the previous program for all EPA configurations
   * - ``plot-all-error-models.py``
     - 3
     - Yes
     - Runs ``nr-sl-error-model-example`` for all configurations and plots the
       curves of the C++ error models, including the SCI-2 curves
   * - ``run-error-model-sweep.py``
     - 4
     - Yes
     - Runs ``nr-sl-error-model-sweep`` over the SNR points of the LLS curves,
       and reports the shift in dB from the LLS curves and the deviation in units
       of the Monte Carlo standard error

The README file in that directory describes how to run each program, its
prerequisites and its output.  In addition, the ``nr-sl-error-model`` test suite,
described in :ref:`NrSlTests`, checks the EPA curves against reference points
sampled from the LLS data.


.. [cttc-nr-v2x] Zoraze Ali, Sandra Lagen, Lorenza Giupponi and Richard Rouil, "3GPP NR V2X Mode 2: Overview, Models and System-Level Evaluation," in IEEE Access, vol. 9, pp. 89554-89579, 2021.

.. [cttc-nr] Natale Patriciello, Sandra Lagen, Biljana Bojovic, and Lorenza Giupponi, “An E2E simulatorfor 5G NR networks,” Simulation Modelling Practice and Theory, vol. 96, p. 101933, 2019.

.. [nist-d2d] Richard Rouil, F. J. Cintrón, A. B. Mosbah, and S. Gamboa, “Implementation and Validation of an LTE D2D Model for ns-3,” in Workshop on Ns-3, 2017.

.. [chase-1985] D. Chase, "Code combining — a maximum-likelihood decoding approach for combining an arbitrary number of noisy packets," IEEE Transactions on Communications, vol. 33, no. 5, pp. 385–393, May 1985.

.. [cheng-2006] J.-F. Cheng, "Coding performance of hybrid ARQ schemes," IEEE Transactions on Communications, vol. 54, no. 6, pp. 1017–1029, June 2006.

.. [brennan-1959] D. G. Brennan, "Linear diversity combining techniques," Proceedings of the IRE, vol. 47, no. 6, pp. 1075–1102, June 1959.

.. [frenger-2001] P. Frenger, S. Parkvall, and E. Dahlman, "Performance comparison of HARQ with Chase combining and incremental redundancy for HSDPA," in IEEE VTC Fall 2001, pp. 1829–1833.

.. [brueninghaus-2005] K. Brueninghaus, D. Astely, T. Salzer, S. Visuri, A. Alexiou, S. Karger, and G.-A. Seraji, "Link performance models for system level simulations of broadband radio access systems," in Proc. IEEE PIMRC, 2005, pp. 2306–2311.

.. [mezzavilla-2012] M. Mezzavilla, M. Miozzo, M. Rossi, N. Baldo, and M. Zorzi, "A lightweight and accurate link abstraction model for the simulation of LTE networks in ns-3," in Proc. ACM MSWiM, 2012.

.. [nist-lls] P. Liu, C. Shen, C. Liu, F. J. Cintrón, L. Zhang, L. Cao, R. Rouil, and S. Roy, "5G New Radio Sidelink Link-Level Simulator and Performance Analysis," in Proc. ACM MSWiM '22, 2022, pp. 75–84.

.. [v2x-channel-ns-3] T. Zugno, M. Drago, S. Lagén, Z. Ali, and M. Zorzi, "Extending the ns-3 spatial channel model for vehicular scenarios," in Proc. Workshop on ns-3, 2021.

.. [nist-error-model] Thomas Henderson, Peng Liu, Chunmei Liu, Fernando J. Cintrón, "Link-to-System Mapping for 5G NR Sidelink System Simulations," Proceedings of the 2025 IEEE World Forum on Public Safety Technology (WF-PST), Orlando, FL, USA, September 2025, pp. 112-117.

.. [Wiesmayr2025] Reinhard Wiesmayr et al., "SALAD: Self-adaptive link adaptation," arXiv preprint arXiv:2510.05784, 2025.

.. [TR38802] 3GPP TR 38.802, Study on New Radio (NR) Access Technology; Physical Layer Aspects (Release 14), v14.2.0, Sep. 2017.

.. [TR37885] 3GPP TR 37.885, Study on Evaluation Methodology of New Vehicle-to-Everything  (V2X) Use Cases for LTE and NR (Rel. 15), V15.3.0, Jun.2019.

.. [TS23287] 3GPP TS 23.287, Architecture enhancements for 5G System (5GS) to support Vehicle-to-Everything (V2X) services.
