.. SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
..
.. SPDX-License-Identifier: NIST-Software

.. _NrSlTests:

NR sidelink tests
=================

This section describes the test suites of the sidelink model.  Their source
files are in ``test/sidelink``.

Tests for sidelink (mode 2) sensing
###################################

The test suite labeled ``nr-sl-sensing`` provides unit tests on the operation
of the sensing algorithm.  The sensing code in ``NrSlUeMac`` has been written
to permit the unit testing of the method
``NrSlUeMac::GetNrSlCandidateResourcesPrivate()``, which implements the logic
of Section 8.1.4 of [TS38214]_.

.. note::

   Although TS 38.214 describes the sensing-based resource selection as a
   PHY layer procedure, the ns-3 implementation places this algorithm in
   ``NrSlUeMac``.  This design choice was made because the algorithm requires
   access to MAC-layer information (transmit history, buffer status) and
   the sensing data from PHY is passed up to MAC for processing.  The unit
   tests therefore test the MAC implementation of this algorithm.

The main data that is provided to this algorithm is the sensing data,
transmit history, and list of candidate slots within the resource selection
window.  The algorithm produces a list of (filtered) candidate resources
based on additional parameters passed into the method, such as the requested
number of contiguous subchannels for the selected candidate resources.  The
unit tests are able to create specific test conditions by creating artificial
sensing data and transmit history and passing it to the algorithm, and then
by inspecting the resulting candidate resources.  In addition, enabling the
ns-3 log component ``NrSlSensingTest`` will allow details of the sensing
data, transmit history, and operation of the algorithm to be provided as
logging output.

The test suite contains three test case classes:

**NrSlSensingTestCase** - Tests the candidate resource selection algorithm:

1.  The test artificially injects sensing data into the first of two
    subchannels in all slots within the sensing window, and this artificial
    data is provided to the algorithm with a request to find resources that
    are one subchannel wide.  The resulting candidates are inspected to check
    that the expected number of sidelink slots in the selection window are
    available and that only the upper subchannel is listed as a candidate
    resource in each slot.

2.  The test repeats the previous test with the previous sensing data, but
    the request for candidate resources instead requests candidates that are
    two subchannels wide.  As a result, the first pass through the algorithm
    will yield no candidates, because the sensing data presence in the lower
    subchannel blocks the inclusion of each slot.  However, in this case, the
    algorithm will raise the RSRP threshold by 3 dB and try again, and the
    second attempt will succeed to find candidates in all slots.  This output
    condition is checked.

3.  The test repeats the previous test but with different sensing data,
    occupying only two slots within the sensing window, and the algorithm is
    requested to find candidate resources.  The test checks that the candidate
    resources do not include slots that correspond to the projection of the
    slots with sensing data into the selection window, based on the configured
    RRI of 100 ms.

**NrSlSensingTransmitHistoryTest** - Tests transmit history exclusion:

4.  This test injects an artificial transmit history that specifies that
    transmissions took place in two slots within the sensing window (with no
    sensing data).  The test code checks that the corresponding slots in the
    selection window (projected forward by the RRI of 100 ms), are not
    candidates.

**NrSlRemoveOldSensingDataTest** - Tests sensing data cleanup:

5.  This test checks that the method ``NrSlUeMac::RemoveOldSensingData()``
    correctly removes old sensing data that falls outside the sensing window.

Tests for sidelink HARQ
#######################

The test suite labeled ``nr-sl-harq`` sets up a small network of sidelink
UEs with small test applications to generate traffic.  It instruments trace
sources to check for specific outcomes induced by the traffic sending pattern
and an error model that can force reception drops to test HARQ operation.

The test suite contains two test case classes:

**TestSidelinkHarq** - Main HARQ functionality tests:

1.  Check basic broadcast, groupcast, and unicast HARQ configurations with
    no packet losses and the number of UEs varying from 2 to 9.  Broadcast
    cases use blind retransmissions (PSFCH period of zero) and expect no
    HARQ feedback.

2.  Check that when HARQ is disabled by QoS rule configuration that no HARQ
    feedback is sent despite the presence of a PSFCH channel.

3.  Check that when HARQ is enabled but PSFCH period is zero (no PSFCH
    channel), that blind retransmissions are used.

4.  Check the basic operation of HARQ under different TDD and SL bitmap
    patterns and numerologies 0, 1 and 2 (the default of the other cases).

5.  Check behavior for PSSCH loss without HARQ enabled.

6.  Check behavior for both dynamic and SPS grants under no loss conditions.

7.  Check behavior for both dynamic and SPS grants when SCI-1 is lost: with
    unicast, there is no HARQ feedback, and with negative-only groupcast, the
    transmitter infers an ACK and does not retransmit.

8.  Check behavior for both dynamic and SPS grants when SCI-2A is lost
    (with unicast, there is no HARQ feedback).

9.  Check behavior for both dynamic and SPS grants when (HARQ timeouts and
    process ID deallocations) when both TBs are lost (HARQ feedback occurs).

10. Check behavior for both dynamic and SPS grants when (HARQ timeouts and
    process ID deallocations) when the first TB is lost (HARQ NACK) but
    second TB is received successfully (HARQ ACK).

    Also check that when the unicast ACK of the first TB is lost, the
    receiver ACKs the retransmission of the TB that it has already decoded,
    without delivering it again.

    Also check that with blind retransmissions, when the first transmission
    of a TB is lost on a HARQ process whose previous TB was decoded, the
    receiver recognizes a later transmission as a new TB from its NDI and
    delivers it.

    Also check that when all transmissions of a TB of an SPS grant are
    missed, so that the next TB on the HARQ process carries the NDI of the
    last TB received, the receiver takes the next TB for a new TB, because no
    prior SCI 1 indicated its first transmission, and delivers it; this is
    checked without HARQ and with two and three blind transmissions.  Also
    check that when the SCI 1 that alone indicates a blind retransmission of
    a decoded TB is missed, the receiver takes that retransmission for a new
    TB and decodes the TB again, and that RLC UM discards the duplicate.

11. Check that IPv4 and IPv6 behavior is the same for a few cases.

12. Check that when two senders collide (collision of TB upon reception),
    that HARQ retransmissions recover the TBs, for unicast, groupcast, and
    broadcast (blind retransmissions).

13. Check the assignment of PSFCH slots to the overall SL pattern for
    various TDD patterns and PSFCH periods.

14. Check that the transmitter toggles the NDI per destination and HARQ
    process, keeping it across the release of the process, and that the
    receiver keeps the NDI, the decoded indication, and the soft-combining
    history per transmitter, destination, and HARQ process.

15. Check that with blind retransmissions, each retransmission is received
    once, on its scheduled slot, although it is announced both by the SCI 1
    of a prior transmission and by its own, and that a retransmission whose
    own SCI 1 is lost is still received.

15. Check HARQ-based sidelink RLF detection: with all feedback received or
    with a NACK, no RLF is indicated even when sl-maxNumConsecutiveDTX is 1;
    one lost feedback indicates RLF with sl-maxNumConsecutiveDTX of 1 but not
    of 2; losing the feedback of both transmissions of a TB indicates RLF with
    sl-maxNumConsecutiveDTX of 2; and groupcast transmissions never indicate
    RLF.  RLF indications are counted with the ``NrSlUeMac::SlHarqRlf`` trace
    source.

Tests for sidelink bandwidth part and UE identity
#################################################

The test suite labeled ``nr-sl-bwp-identity`` checks that a sidelink
bandwidth part is identified by its frequency, and a sidelink UE by its
IMSI-derived identity, independently of the index of the bandwidth part
within the UE.  Each test case builds its own small scenario with the
static error model and no sensing.

**NrSlCrossIndexInteropTestCase** (``sl-cross-index-interop``) - A UE
installed with ``InstallUuPc5UeDevice()`` (Uu at index 0, sidelink at
index 1) sends unicast traffic with HARQ feedback to a sidelink-only UE
(sidelink at index 0).  Both use one preconfiguration.  All packets must
be received, and the transmitter must receive at least one HARQ ACK
(reported by the ``HarqFeedbackReceived`` trace of ``NrSlUeMacHarq``).

**NrSlRxBandFilterTestCase** (``sl-rx-band-filter``) - Two UE pairs use
non-overlapping sidelink bandwidth parts (5.87 and 5.91 GHz) of one
``MultiModelSpectrumChannel``, each pair with its own preconfiguration
and a unicast flow with HARQ feedback.  The transmitter identities seen in
the ``RxPscchTraceUe`` and ``RxPsschTraceUe`` traces and the node ids of
the senders of received PSFCH must all belong to the UE's own pair, and
each pair must deliver all packets.  Since the channel already skips
receivers whose spectrum model is orthogonal to the transmitter's, the
case also delivers a PSFCH signal with an all-zero received PSD directly
to one ``NrSlSpectrumPhy`` and checks that it is not processed.  It also
delivers a signal from a non-NR transmitter (a ``WaveformGenerator``) to
another ``NrSlSpectrumPhy``, which must receive it without error.

**NrSlRntiUniqueTestCase** (``sl-rnti-unique``) - A gNB (no EPC, ideal
RRC), an out-of-coverage sidelink-only UE with IMSI 1, and an in-coverage
UE (Uu at index 0, sidelink at index 1) that attaches and receives RNTI 1
from the gNB.  After sidelink bearer activation, the test checks that the
Uu RNTI indeed equals the other UE's identity (otherwise the case is
vacuous), that the sidelink MAC and PHY of each UE carry that UE's own
identity (``NrSlUeRrc::GetSlUeIdentity()``, the 16 least significant bits
of the IMSI), that the two identities differ, and that the Uu MAC and PHY
of the in-coverage UE keep the gNB-assigned RNTI.

**NrSlInCoverageRxBearerTestCase** (``sl-incoverage-rx-bearer``) - The
scenario of ``sl-rnti-unique``, with a unicast flow in each direction
between the two UEs, each on a bidirectional bearer activated on both UEs
after the in-coverage UE is connected; the second flow starts half a
packet interval later, so that the selection windows of the two UEs do not
overlap and half-duplex does not cause losses.  The test checks that the
in-coverage UE is RRC connected and that all packets are delivered in both
directions, so that an RRC-connected UE can activate receive bearers.

Tests for the default scheduler
###############################

Tests for the default scheduler (``NrSlUeMacSchedulerDefault``) are split
across two test files.  The scheduler is also covered by the verification
suite ``nr-sl-scheduler-verification`` (see Verification tests of resource
selection).

Unit tests (nr-sl-scheduler-test.cc)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The test suite labeled ``nr-sl-scheduler`` provides unit tests that directly
exercise scheduler methods.  The test design uses a base class
``NrSlSchedulerTestCase`` that provides a simple two-node sidelink setup,
with subclasses defining specific test scenarios.

1.  **NrSlSchedulerMcsConfigTestCase**: This test verifies that the MCS value
    for a destination can be
    configured to a non-default value even before there is any traffic for
    that destination.  It also verifies that the MCS for a destination can
    be changed during an active flow.  The test sends 10 packets at 1-second
    intervals, changes the MCS from 1 to 2 at time 10 seconds, and verifies
    that packets received before 10 seconds used MCS 1 while packets after
    used MCS 2.

2.  **NrSlSchedulerMultipleTbTestCase**: This test verifies that when a
    packet exceeds the capacity of a single TB, the scheduler creates
    multiple grants at the same scheduling trigger time.  A 300-byte UDP
    packet (which expands to roughly 335 bytes at the RLC) requires two
    TBs at MCS 0 (185-byte TB, 183-byte payload).  The test asserts that
    exactly two dynamic grants are created in the same slot and that the
    candidate resource pool shrinks between the first and second grant
    allocation.

3.  **NrSlSchedulerNumTbCalculationTestCase**: This test verifies
    ``CalculateNumTbNeeded()`` for the boundary case where a packet fits
    exactly within one TB.  A 148-byte UDP packet expands to a 183-byte
    RLC PDU, which fits in a single 185-byte TB (183-byte payload plus
    2-byte MAC subheader).  The test asserts that exactly one grant is
    created.

4.  **NrSlSchedulerHarqExhaustionTestCase**: This test verifies scheduler
    behavior when a large packet requires more TBs than the 16 available
    HARQ process IDs.  A 4000-byte UDP packet requires 23 TBs at MCS 0.
    The test asserts that 16 grants are created in the first batch
    (exhausting all HARQ IDs), and 7 additional grants are created one at
    a time as HARQ processes are freed after transmission.  It also
    verifies that all grants use unique transmission slots and that each
    later grant has a distinct allocation time.

5.  **NrSlSchedulerSpsTestCase**: This test validates baseline SPS grant
    behavior by sending 100 packets at 20 ms intervals on an SPS logical
    channel.  The test asserts that all 100 packets are received and that
    every packet arrives with end-to-end latency under 20 ms.

6.  **NrSlSchedulerSpsJitterTestCase**: This test sends 10 packets on an
    SPS logical channel at a nominal 20 ms interval, but introduces jitter
    by modifying the inter-packet interval at specific times (30 ms, then
    10 ms, then back to 20 ms).  The jitter causes two packets to queue
    before an SPS grant is available.  The test is parameterized by packet
    size and MCS:

    - At MCS 0 with 20-byte and 130-byte packets, the TB is too small
      for two packets, so a supplemental dynamic grant is triggered.
    - At MCS 14 with 20-byte packets, TB expansion absorbs both packets
      in a single grant (no supplemental grant needed).
    - At MCS 14 with 100-byte packets, the TB cannot hold two packets,
      so a supplemental dynamic grant is required.

    The test asserts that all packets are received within the latency
    deadline and that the expected number of supplemental grants are
    created.

7.  **NrSlSchedulerDynamicTbExpansionTestCase**: This test verifies that
    TB expansion at grant publication time allows a dynamic grant to carry
    more data than the original buffer that triggered it.  A 20-byte
    UdpClient packet (which includes the 12-byte SeqTsHeader) expands to
    a 53-byte RLC SDU (20 + 8 UDP + 20 IP + 5 PDCP), producing a 55-byte
    buffer status (53 + 2 estimated RLC header).  At MCS 14, the scheduler
    fits this in 1 subchannel (TB 253 bytes, payload 251 bytes).  Two
    packets are sent 2 ms apart so that the first packet triggers a grant
    sized for 55 bytes before the second packet arrives.  The second packet
    arrives before the first grant publishes and triggers a second grant
    for the excess.  At publication of the first grant, TB expansion gives
    the full 251-byte payload to the RLC, which dequeues both packets
    (110 bytes total).  The test asserts that both packets are received at
    the receiver before the second dynamic grant is published, proving that
    the first grant carried both packets via TB expansion.

8.  **NrSlSchedulerRlcSegmentationTestCase**: This test verifies that the
    scheduler correctly accounts for RLC segmentation overhead when
    multiple SDUs span TB boundaries.  Three SDUs (100, 100, and 160
    bytes) produce a 366-byte buffer.  At MCS 0, the scheduler accounts
    for the 2-byte per-segment RLC header overhead and allocates 3 TBs
    (ceil(366/181) = 3) rather than the 2 that would be computed without
    the overhead adjustment.  The test also connects a trace source on the
    RLC transmit buffer to verify that no stray bytes remain after
    transmission.

9.  **NrSlSchedulerSpsReselectionTestCase**: This test verifies that the
    scheduler correctly reselects SPS grants with new resources after
    each time that the reselection counter expires. This test is run
    with slProbResourceKeep set to the minimum value of 0.

10. **NrSlSchedulerSpsReselectionTestCase**: This test verifies that the
    scheduler usually keeps but sometimes reselects SPS grants with new
    resources after each time that the reselection counter expires. This
    test is run with slProbResourceKeep set to the maximum value of 0.8.
    It also checks that each grant is published to the MAC exactly T1 slots
    before its first slot, for T1 values of 1, 2 and 3 slots.

11. **NrSlSchedulerSpsMcsAdaptationTestCase**: This test verifies SPS
    grant MCS adaptation across four phases of channel quality, driven
    by scheduled position steps under the static error model with the
    Ideal MCS controller installed.  The MCS of an existing SPS grant
    follows the channel down and back up (checked through the McsChange
    trace and the per-TB MCS at the receiver); when the MCS drops so far
    that the grant's TB capacity falls below the per-period arrivals,
    supplemental dynamic grants bridge the shortfall until counter-expiry
    reselection re-fits the grant to the degraded channel.  The run
    completing is also a regression check for a multi-LC HARQ
    transport-block-size abort triggered by a large downward MCS swing
    on a grant carrying two logical channels.

12. **NrSlSchedulerHarqLifecycleTestCase**: This test verifies that HARQ
    process IDs are managed correctly across the SPS grant lifecycle, by
    counting the grant creation, reuse, and publication events of the
    scheduler and the HARQ process ID allocation, deallocation, and timeout
    events of ``NrSlUeMacHarq``.  The flow is sent at 100 ms intervals,
    matching the RRI.  When resources are kept (``slProbResourceKeep`` of
    0.8), the test checks that some grants are reused and that kept grants
    do not deallocate their HARQ process ID.  When resources are always
    reselected, it checks that no grant is reused and that the HARQ process
    IDs of the old grants are deallocated.  When the flow has fewer packets
    than the reselection counter (premature exhaustion), it checks that the
    grant is not reused and that its HARQ process ID is deallocated.  Each
    of these three scenarios is run with three transmission modes: a single
    transmission per TB (HARQ disabled), blind retransmissions (HARQ enabled
    without PSFCH, ``SlMaxTxTransNumPssch`` of 3), and retransmissions with
    HARQ feedback (HARQ enabled with a PSFCH period of 4 slots,
    ``SlMaxTxTransNumPssch`` of 3).  Every SPS grant is checked to select
    one resource per reservation period for a single transmission and three
    for the other two modes.  A last case checks premature exhaustion when
    there is no data at the last slot of the grant.

13. **NrSlSchedulerDynamicMultiPriorityTestCase**: This test verifies that,
    for dynamic grants, the data already allocated to existing grants is
    subtracted once from the buffer of logical channels with different
    priorities to one destination.  Two dynamic logical channels with
    priorities 1 and 2 each receive a 100-byte packet, which triggers a
    grant carrying both.  One slot later, before that grant is published,
    each receives a 40-byte packet.  The test checks that a second dynamic
    grant is created before the first one is published, and that all four
    packets are received.

14. **NrSlSchedulerSpsRriPriorityTestCase**: This test verifies that SPS
    logical channels with different RRIs are not multiplexed in one grant when
    they also have different priorities.  Three SPS logical channels to one
    destination, with priorities 1, 2 and 3 and RRIs of 100 ms, 50 ms and
    50 ms, need a grant in the same scheduling round.  The test checks that
    every logical channel is granted resources, and only in grants with its RRI.

15. **NrSlSchedulerSupplementalDstTestCase**: This test verifies that
    supplemental dynamic grants are determined per destination, since LC IDs
    are reused across destinations.  A destination with an SPS grant receives
    a packet that is larger than the grant can carry, in the same slot as the
    first packet for a second destination.  The test checks that the first
    destination gets a supplemental dynamic grant, and that the second one
    gets an SPS grant and no dynamic grant.

Multiple logical channel tests (nr-sl-multi-lc-scheduler-test.cc)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The test suite labeled ``nr-sl-scheduler-multi-lc`` tests how the default
scheduler multiplexes and prioritizes multiple logical channels (LCs).  The
scenario is based on the example ``nr-sl-multi-lc-example.cc``: two
out-of-coverage UEs 20 m apart, where the first UE sends three CBR flows to
the second, each flow mapped to its own sidelink data radio bearer (LCIDs 5,
6 and 7 in activation order, per destination).  The test records the grants
reported by the scheduler's ``GrantCreated`` trace source and the
application-level transmissions and receptions.

Every run checks that all transmitted packets are received, that the number
of transmitted packets matches the configured traffic, and that the mean
packet delay is below a loose bound (10 ms).  Every grant is checked for the
following properties: all slots carry the same destination and the same LC
payload; each reservation period spans no more than the selection window
(T2 - T1 slots) and starts at least T1 slots after the grant is created; every
transmission carries an SCI 1-A that indicates the correct number of slots;
successive
transmissions are at least ``MinTimeGapPsfch`` slots apart when HARQ
feedback is used; and the reservations of an SPS grant (``nSelected`` times
the resource reselection counter) repeat with a period of the RRI.  The
number of transmissions per reservation period is also checked for every
grant: one without HARQ; ``sl-MaxTxTransNumPSSCH`` (5) with blind
retransmissions; and, with HARQ feedback, between one and
``sl-MaxTxTransNumPSSCH``, with at least one grant of the run including a
retransmission.  With HARQ feedback, the number of transmissions that
satisfy the ``MinTimeGapPsfch`` constraint depends on the random resource
selection, so it is not fixed.  Exact slot numbers and delay values are not
checked.

The following test cases are implemented:

1.  **Dynamic groupcast with HARQ feedback**: All three flows are dynamic,
    groupcast, and of equal priority.  The first grant carries all three
    LCs.

2.  **Dynamic groupcast without HARQ**: As above with HARQ disabled.  The
    first grant carries all three LCs in a single transmission.

3.  **Dynamic groupcast with blind retransmissions**: As in the first case
    but with a PSFCH period of zero, so that retransmissions are blind.  The
    first grant carries all three LCs, and every grant has five
    transmissions, since no MinTimeGapPsfch constraint applies.

4.  **Priority tie without PriorityToSps**: Flows 1 and 2 are dynamic and
    flow 3 is SPS, all of equal priority.  The first grant is the dynamic
    grant for LCs 5 and 6.

5.  **Priority tie with PriorityToSps**: As above with the scheduler
    attribute ``PriorityToSps`` set.  The first grant is the SPS grant for
    LC 7.

6.  **Highest-priority destination first**: Flow 1 is unicast
    (dstL2Id=2, priority 3), flow 2 is groupcast (dstL2Id=254, priority 2),
    and flow 3 is broadcast (dstL2Id=255, priority 1, the highest), so each
    flow uses a separate LC.  The first grant is for the broadcast
    destination, without HARQ, as broadcast has no HARQ feedback.

7.  **Random tie-break between equal-priority destinations**: The unicast
    and groupcast flows have equal priority (1), above that of the broadcast
    flow (2), so the choice between them is made by a random draw.  The
    scenario is run with ``RngRun`` values 1 to 16; the broadcast
    destination must never be scheduled first, and each of the unicast and
    groupcast destinations must be scheduled first in at least one run.

8.  **SPS with non-uniform RRI**: All flows use SPS, with an RRI of 100 ms
    for flows 1 and 3 and 50 ms for flow 2.  The first grant is for LC 6
    (its packets arrive first); a later grant carries LCs 5 and 7
    together, and no grant carries LC 6 together with another LC.

9.  **Delete one of several bearers to a destination**: The default
    scenario (LCs 5, 6 and 7 to the groupcast destination).  Partway
    through the traffic, the bearer of flow 1 is deleted on the transmitting
    UE with ``NrSlEpcUeNas::DeleteNrSlBearer()``, given a QoS rule equal to the one
    activated.  No grant created after the deletion carries LC 5, no packet
    of flow 1 is received after the deletion, and flows 2 and 3 deliver
    every packet.

Tests for the Ideal MCS Controller
##################################

The test suite labeled ``nr-sl-ideal-mcs-controller`` tests the
``NrSlIdealMcsController`` class, which selects the highest MCS whose
predicted BLER, based on the SNR observed at the destination and the
configured error model, does not exceed the target BLER.

**NrSlIdealMcsControllerTest** - Tests MCS selection logic:

Each test case runs a small two-UE unicast simulation (using the UMi LOS
path loss model) that sends two packets, parameterized by the error model
type (static or EPA), the distance between the UEs, the SINR margin, and
the target BLER.  The first packet is sent at MCS 0 (no reception
history); its reception provides the SNR observation that determines the
MCS of the second packet.  Each test case checks, via the scheduler's
``GrantSelection`` and PSCCH scheduling traces, that the controller
selects the expected MCS and that the expected number of packets is
received.  The test cases cover:

- Decreasing distance yielding increasing MCS (e.g., with the static
  error model and a 0.1 target BLER, 10000 m yields MCS 0, 1000 m yields
  MCS 14, 800 m yields MCS 19, and 100 m yields MCS 28)
- A non-zero SINR margin lowering the selected MCS at the same distance
- A more stringent target BLER lowering the selected MCS at the same
  distance
- The same checks against the EPA error model
- ``HarqAwareTarget`` cases in which the target applies to the
  soft-combined effective BLER, and ``DynamicNumTx`` cases in which the
  controller also selects the announced number of transmissions

One HARQ-aware case additionally probes ``ConfirmGrantMcs()`` at its
operating point, where the expected MCS meets the target only through
soft combining of three transmissions: a query with the per-TB
transmission count pinned to one must select a lower MCS rather than
the soft-combining selection.

Tests for the OLLA MCS Controller
#################################

The test suite labeled ``nr-sl-olla-mcs-controller`` tests the
``NrSlOllaMcsController`` class.

**NrSlOllaDecayedOffsetTestCase** - Tests the offset recovery
arithmetic of ``DecayedOffset()``: the offset is unchanged before the
decay start time and at a decay rate of 0; it decays linearly toward
zero from either sign; it stops at zero rather than changing sign; and
decay accumulates from the later of the decay start time and the last
offset write time, so repeated applications do not double-count elapsed
time.

The remaining cases are system tests sharing a two-node scenario in the
style of the ideal-controller suite (LogDistance exponent-4 loss, static
error model, known SINR per distance), with a PSFCH-configured pool and
one transmission per transport block so that each TB produces one HARQ
feedback event.

**NrSlOllaOffsetAdapterTestCase** - Replays the recorded HARQ feedback
sequence through the documented adapter rules (ACK step derived from
``PenaltyStep`` and ``TargetBler``, NACK/TIMEOUT penalty, boundary
clamping at MCS 0/28, offset limits) and requires the offset reported
by every ``SinrEstimate`` trace event to match.  Three configurations:
mixed feedback at 800 m, ACK-only clamping at 400 m, and unclamped
offset growth at 400 m.

**NrSlOllaClosedLoopConvergenceTestCase** - At a fixed 800 m distance,
checks that the post-warmup feedback error rate lies near ``TargetBler``
and the announced MCS stays within a small band around the feasibility
boundary.

**NrSlOllaFadeResponseTestCase** - Steps the receiver from 400 m to
1000 m mid-run and checks that the announced MCS follows the SNR drop
downward within a bounded window and settles in a band around the new
boundary while data continues to flow.

**NrSlOllaStarvationRecoveryTestCase** - Steps the receiver from 400 m
to 1910 m, deep enough that the post-fade NACK burst leaves the offset
blocking every MCS selection.  With ``OffsetDecayRate`` 0 the
destination must stay starved for the rest of the run; with the default
rate, transmissions must resume after the offset decays and data must
be delivered again.

**NrSlOllaStaleEstimateTestCase** - At a fixed 800 m distance, pauses
traffic for longer than ``StalenessTime`` and then resumes it.  The
first announced transmission after the pause must carry MCS 0 (the
stale channel estimate reverts to the no-history behavior); that
transmission refreshes the estimate, and the selection must return to
the band around the feasibility boundary while data flows again.

Tests for the Thompson Sampling MCS Controller
##############################################

The test suite labeled ``nr-sl-thompson-sampling-mcs-controller`` tests
the ``NrSlThompsonSamplingMcsController`` class.  Rather than running a
full ns-3 sidelink simulation, the tests run a lightweight trial loop
against a two-state (LOS/NLOS) Markov channel simulator with Gaussian
small-scale fading, approximating a pedestrian urban channel.  For each
trial, the channel simulator generates an instantaneous SNR, an MCS is
selected, the EPA error model provides the BLER at that SNR, and the
trial outcome is drawn from Bernoulli random variables for both decoding
success and an optional collision probability.

The test suite contains two test case classes:

**NrSlThompsonSamplingMcsControllerTest** - Validates the test framework
itself using an oracle: for each trial, the highest MCS meeting the
target BLER at the instantaneous SNR is selected by binary search on the
error model.  The test checks that the resulting packet delivery ratio is
at least (1 - targetBler) * (1 - collisionRate), within a tolerance for
statistical variation, under constant SNR, fading, and Markov-transition
channels, with and without collisions.

**NrSlThompsonSamplingAlgorithmTest** - Runs the Thompson Sampling
controller in the same trial loop, feeding each decode outcome back to
the controller as the equivalent of HARQ ACK/NACK feedback.  Because the
algorithm explores, it will not match the oracle; the test checks that
the packet delivery ratio remains well above random MCS selection and
that the mean selected MCS is above zero, for the same set of channel
conditions used in the oracle tests.

Tests for the SL RLC UM
#######################

The test suite labeled ``nr-sl-rlc-um`` tests the sidelink RLC Unacknowledged
Mode implementation.

**NrSlRlcUmOneSduTestCase** - Tests basic RLC UM operation:

- Verifies that a single SDU is correctly transmitted and received
- Tests segmentation and reassembly

**NrSlRlcUmPdbTestCase** - Tests Packet Delay Budget handling:

- Verifies that packets exceeding their PDB are correctly discarded
- Tests the interaction between PDB and RLC queue management

**NrSlRlcUmRxTestCase** - Tests the receive path by injecting PDUs through the
MAC SAP:

- With ``OutOfOrderDelivery`` true, verifies that new and late PDUs are delivered
  immediately and that duplicates are discarded, around holes that are later
  filled and holes that t-Reordering gives up on
- With ``OutOfOrderDelivery`` false, verifies that PDUs after a hole wait until it
  is filled or t-Reordering expires
- Verifies both modes across the 10-bit SN wrap
- With ``OutOfOrderDelivery`` true, segments SDUs across PDUs with a transmitting
  ``NrSlRlcUm`` and verifies that every SDU is delivered once and byte-exact when
  the PDUs arrive in reverse order, with two PDUs swapped, or with a duplicated
  PDU; when the PDU carrying only a middle segment of an SDU is lost, verifies
  that the SDU is never delivered and that its other segments are discarded
  once t-Reordering gives the lost PDU up

**NrSlRlcUmBsrTestCase** - Tests the header bytes in the buffer status report:

- Verifies that the reported buffer is the queued data plus the header of the
  PDUs that carry it (a 2-byte fixed part per PDU and E/LI fields of 2, 1, 2, 1...
  bytes), for one, three and five SDUs, for an SDU above 2047 bytes, which ends
  its PDU, and for a 1-byte last SDU
- Verifies that transmission opportunities of the reported size drain the buffer

Tests for SL Transport Block Size
#################################

The test suite labeled ``nr-sl-transport-block-size`` tests the TB size
calculation in ``NrSlCommResourcePool::GetTransportBlockSize()``.

**NrSlTransportBlockSizeTest** - Tests TB size calculation:

- Verifies TB size calculations match expected values from TS 38.214
- Tests various combinations of MCS, number of subchannels, and symbols
- Validates against reference values from the NIST Link Level Simulator
- Tests PSCCH lengths of one and three symbols, with and without PSFCH,
  against values calculated from TS 38.214
- Verifies a TB size of zero when the overhead leaves no resource elements,
  and the TB size for a small number of information bits

**NrSlSlotStructureTest** - Tests the slot structure of the resource pool:

- For a sidelink region shorter than the slot that does not start at symbol 0,
  and a PSCCH of two symbols, verifies the symbols of PSCCH, PSSCH and PSFCH
- Verifies that the transmit opportunities of the pool have the same structure

Tests for sidelink interference
###############################

The test suite labeled ``nr-sl-interference`` tests ``NrSlInterference`` and
``NrSlChunkProcessor``, which report the SINR, the interference and the
received power of each signal received at the same time.  The signals are added
directly, without a PHY, and the reports are compared with values calculated by
hand.  The test cases check:

- One signal and noise
- An interferer in part of the RBs during part of the reception, for which the
  reported values are averages over time
- Two signals received at the same time, in different RBs and with an RB in
  common, where each is interference to the other
- A reception of two signals followed by a reception of one signal, which must
  report only the latter
- A change of the noise power spectral density during a reception, which aborts
  the reception without a report; the later expiry of its signal must not
  affect the next reception
- A reception after the expiry of an extremely strong or infinite signal, which
  must not affect the calculated interference, as in the
  ``nr-interference-saturating-signal`` test suite

Tests for SL Error Model
########################

The test suite labeled ``nr-sl-error-model`` tests the sidelink PHY error
model.

**NrSlStaticErrorModelTest** - Tests error model behavior:

- Verifies BLER calculations for various SINR values
- Tests both PSCCH and PSSCH error models
- Validates error model outputs against expected values

**NrSlEpaErrorModelTest** - Tests the EPA error model analogously to the
static error model test.

**NrSlEpaAlignmentTest** - Tests that the EPA model's erfc curves align
with the link simulation reference data:

- One test case per (numerology, Ntx, RB anchor) configuration (20 cases)
- Compares the runtime TBLER against embedded reference points sampled
  from the link simulation curves, requiring agreement within 0.15 in
  log10(TBLER)
- Verifies that the measured TBLER inversions at the modulation order
  boundaries (MCS 9/10 and 16/17, for Ntx >= 2) are reproduced: at each
  probe SNR, the higher MCS of the pair must report the lower TBLER

The validation of the error models against the link-level simulation data, with
the programs in ``utils/sidelink``, is described in
:ref:`NrSlErrorModelValidation`.

Tests for SCI Headers
#####################

The test suite labeled ``nr-sl-sci-headers`` tests the serialization and
deserialization of Sidelink Control Information headers.

**NrSlSciF1aTestCase** - Tests SCI Format 1-A:

- Verifies correct encoding and decoding of SCI 1-A fields
- Tests priority, frequency resource assignment, time resource assignment,
  and other SCI 1-A parameters

**NrSlSciF2aTestCase** - Tests SCI Format 2-A:

- Verifies correct encoding and decoding of SCI 2-A fields
- Tests HARQ process ID, NDI, source/destination L2 IDs, and other
  SCI 2-A parameters

Tests for the sidelink NAS
##########################

The test suite labeled ``nr-sl-epc-ue-nas`` tests the management of sidelink
bearers and packet filters by ``NrSlEpcUeNas``.  The NAS is driven through
its SAPs, with a mock RRC that assigns the logical channel IDs.  The test
cases check that:

- Generic destination packet filters, as maintained by a routing protocol
  with ``AddDestinationToPacketFilters()`` and
  ``RemoveDestinationFromPacketFilters()``, are confined to the default
  bearers.
- Packets are classified to the correct bearer after bearers are
  deactivated and reactivated, or after a destination moves to a different
  next hop.
- Bearers are selected by QoS rule precedence, once per destination, including
  for multicast packets.
- A UE in connected mode sends packets that match no sidelink bearer on the
  uplink.
- IPv6 unicast QoS rules match a single remote address.
- ``DeleteNrSlBearer()`` with a QoS rule equal to an activated one deletes only
  that bearer, and a deletion through the service SAP with logical channel
  ID 0 deletes all bearers to the destination.

Tests for the sidelink helper
#############################

The test suite labeled ``nr-sl-helper-uu-pc5`` tests the installation of UEs
with both Uu and PC5 bandwidth parts by ``NrSlHelper::InstallUuPc5UeDevice()``.
It checks that the Uu and PC5 MAC, PHY and spectrum PHY types are installed
on the intended bandwidth parts, and that the ``SetUu...Attribute()`` and
``SetPc5...Attribute()`` settings reach only their own bandwidth parts.  It
also checks that the sidelink error model type is taken from the
``NrSlSpectrumPhy::SlErrorModelType`` attribute unless
``SetSlErrorModelTypeId()`` is called, and that a type set between two
installs applies only to the UEs of the later install.

The same suite tests the single bandwidth part
``NrSlHelper::InstallPc5UeDevice()``.  Through the static getters
``GetPc5Mac()``, ``GetPc5Phy()``, ``GetSlScheduler()`` and
``GetSlMcsController()``, it checks that the preconfiguration from an
``NrSlPreconfigurationFactory`` is applied to the PHY, and that the
attributes set with ``SetSlSchedulerAttribute()``,
``SetSlMcsControllerTypeId()``, ``SetSlMcsControllerAttribute()`` and
``SetSlErrorModelAttribute()`` reach the installed objects.  Without a
factory, it checks the defaults: numerology 0, a single isotropic antenna
element and no MCS controller.

Tests for the sidelink stats tables
###################################

The test suite labeled ``nr-sl-stats-helper`` tests the classes that write
sidelink traces to SQLite tables.  For each table, it writes a row with a
different value in each field and reads the row back by column name, which
detects values written to the wrong column.  For the application packet table,
it also checks that the local address replaces an unset source address, or
otherwise an unset, multicast or IPv4 broadcast destination address, for IPv4
and IPv6.  The functions common to all tables are tested by the
``nr-sqlite-stats-table`` test suite.

Sidelink preconfiguration factory
#################################

The test suite labeled ``nr-sl-preconfiguration-factory`` tests
``NrSlPreconfigurationFactory``.  It checks that each attribute is written
to its field of the ``SidelinkPreconfigNr`` structure, that the carrier
frequency and bandwidth are taken from a ``BandwidthPartInfo``, and that
every legal value of an attribute that is encoded as a TS 38.331 enumeration
decodes to the value that was set.  It also checks that the factory builds
the same structure as a preconfiguration written by hand with the TS 38.331
encoded values, for the configuration of ``nr-sl-example.cc`` and for the
single-carrier defaults that ``NrSlHelper`` used before the factory.

Verification tests of resource selection
########################################

The test suites labeled ``nr-sl-sensing-verification`` and
``nr-sl-scheduler-verification`` verify the Mode 2 resource selection against
the 3GPP specifications: the sensing-based selection of candidate resources
of TS 38.214 Sec. 8.1.4, as performed by the MAC, and the selection of
resources and grants of TS 38.321 Sec. 5.22.1, as performed by the default
scheduler.  Each test case checks one rule, in a small scenario with
numerology 0, a pool that includes every slot, and selection triggered at a
fixed slot.  The test cases are named by a label ``SL_VER.<group>.<slug>``,
and each sub-case writes a trace file named after its label.

The ``nr-sl-sensing-verification`` suite covers the selection and sensing
windows (including the default T_proc,0 per numerology, and T2 bounded by
T2min and the packet delay budget), the configuration
of reservation periods and RSRP thresholds, the half-duplex exclusion of
step 5 and its fallback, the exclusion of step 6 (periodic projection of
sensed reservations, announced retransmissions, the number of projected
periods Q, the C_resel reservations of a candidate, busy slots and the
priority-based RSRP thresholds), and the 3 dB threshold increase of step 7.

The ``nr-sl-scheduler-verification`` suite covers the reselection counter
and ``sl-ProbResourceKeep``, the removal of candidates that overlap the UE's
own grants, the PSSCH length of SPS periods, whole-slot exclusion, the
selection of blind retransmissions and of resources separated by the
minimum HARQ time gap, the 31-slot reservation window and the resources
indicated by each SCI format 1-A, and the limits on the periods of an SPS
grant.  A few system-level test cases check, over longer runs, that the
grants of a UE do not overlap each other, that sensing separates the SPS
grants of two UEs, and that the reselection counter decrements only in
periods with data.

The rule checked by each test case is described in the comment of its class
in the source files.
