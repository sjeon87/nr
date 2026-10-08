// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

#ifndef NR_SL_BWP_LOOKUP_H
#define NR_SL_BWP_LOOKUP_H

#include "ns3/nr-export.h"
#include "ns3/ptr.h"

#include <cstdint>

namespace ns3
{

class NrUeNetDevice;
class NrSlUeMac;
class NrSlUePhy;

/**
 * @ingroup nr
 *
 * @brief Lookup of the sidelink objects of a UE by sidelink bandwidth part
 *
 * Bandwidth part IDs are local to a device, so the same sidelink bandwidth
 * part (BWP) may have different IDs on different UEs.  Across devices, a
 * sidelink BWP is identified by its center frequency, as in the
 * slCenterFrequency of the sidelink preconfiguration: two center frequencies
 * identify the same sidelink BWP if they map to the same ARFCN.
 *
 * An object that belongs to a sidelink BWP (MAC, scheduler, PHY) finds its own
 * center frequency through its own BWP, and finds the objects of the same BWP
 * on another device with the methods of this class.
 */
class NR_EXPORT NrSlBwpLookup
{
  public:
    NrSlBwpLookup() = delete;

    /**
     * @brief Tell whether two center frequencies identify the same sidelink BWP
     *
     * @param centerFrequencyA the first center frequency (Hz)
     * @param centerFrequencyB the second center frequency (Hz)
     * @return true if both frequencies map to the same ARFCN
     */
    static bool IsSameSlBwp(double centerFrequencyA, double centerFrequencyB);

    /**
     * @brief Get the sidelink MAC of a device on the sidelink BWP with a
     *        given center frequency
     *
     * Only the sidelink BWPs of the device, as stored in its NrSlUeRrc, are
     * considered.  It is an error for more than one of them to match.
     *
     * @param device the UE device
     * @param slCenterFrequency the center frequency of the sidelink BWP (Hz)
     * @return the sidelink MAC, or nullptr if the device has no sidelink BWP
     *         with this center frequency (for example, a Uu-only UE)
     */
    static Ptr<NrSlUeMac> GetNrSlUeMac(Ptr<const NrUeNetDevice> device, double slCenterFrequency);

    /**
     * @brief Get the sidelink PHY of a device on the sidelink BWP with a
     *        given center frequency
     *
     * Only the sidelink BWPs of the device, as stored in its NrSlUeRrc, are
     * considered.  It is an error for more than one of them to match.
     *
     * @param device the UE device
     * @param slCenterFrequency the center frequency of the sidelink BWP (Hz)
     * @return the sidelink PHY, or nullptr if the device has no sidelink BWP
     *         with this center frequency (for example, a Uu-only UE)
     */
    static Ptr<NrSlUePhy> GetNrSlUePhy(Ptr<const NrUeNetDevice> device, double slCenterFrequency);

  private:
    /**
     * @brief Get the ID of the sidelink BWP of a device with a given center
     *        frequency
     *
     * @param device the UE device
     * @param slCenterFrequency the center frequency of the sidelink BWP (Hz)
     * @param [out] bwpId the BWP ID, if found
     * @return true if the device has a sidelink BWP with this center frequency
     */
    static bool GetSlBwpId(Ptr<const NrUeNetDevice> device,
                           double slCenterFrequency,
                           uint8_t& bwpId);
};

} // namespace ns3

#endif // NR_SL_BWP_LOOKUP_H
