// Copyright (c) 2011 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only
//
// Author: Manuel Requena <manuel.requena@cttc.es>

#include "nr-pdcp-header.h"

#include "ns3/log.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrPdcpHeader");

NS_OBJECT_ENSURE_REGISTERED(NrPdcpHeader);

NrPdcpHeader::NrPdcpHeader()
    : m_dcBit(0xff),
      m_sequenceNumber(0xfffa)
{
}

NrPdcpHeader::~NrPdcpHeader()
{
    m_dcBit = 0xff;
    m_sequenceNumber = 0xfffb;
}

void
NrPdcpHeader::SetDcBit(uint8_t dcBit)
{
    m_dcBit = dcBit & 0x01;
}

void
NrPdcpHeader::SetSequenceNumber(uint32_t sequenceNumber)
{
    m_sequenceNumber = sequenceNumber & (m_snBits >= 18 ? 0x3FFFFU : 0x0FFFU);
}

void
NrPdcpHeader::SetSnFieldLength(uint8_t snBits)
{
    m_snBits = (snBits >= 18) ? 18 : 12;
}

uint8_t
NrPdcpHeader::GetSnFieldLength() const
{
    return m_snBits;
}

uint8_t
NrPdcpHeader::GetDcBit() const
{
    return m_dcBit;
}

uint32_t
NrPdcpHeader::GetSequenceNumber() const
{
    return m_sequenceNumber;
}

TypeId
NrPdcpHeader::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NrPdcpHeader")
                            .SetParent<Header>()
                            .SetGroupName("Nr")
                            .AddConstructor<NrPdcpHeader>();
    return tid;
}

TypeId
NrPdcpHeader::GetInstanceTypeId() const
{
    return GetTypeId();
}

void
NrPdcpHeader::Print(std::ostream& os) const
{
    os << "D/C=" << (uint16_t)m_dcBit;
    os << " SN=" << m_sequenceNumber;
}

uint32_t
NrPdcpHeader::GetSerializedSize() const
{
    return (m_snBits >= 18) ? 3 : 2;
}

void
NrPdcpHeader::Serialize(Buffer::Iterator start) const
{
    Buffer::Iterator i = start;

    if (m_snBits >= 18)
    {
        // TS 38.323 Sec. 6.2.2.2: D/C (bit 7), R, 18-bit SN across 3 bytes (bit 6 marks 18-bit)
        i.WriteU8((m_dcBit << 7) | 0x40U | ((m_sequenceNumber >> 16) & 0x03U));
        i.WriteU8((m_sequenceNumber >> 8) & 0xFFU);
        i.WriteU8(m_sequenceNumber & 0xFFU);
    }
    else
    {
        i.WriteU8((m_dcBit << 7) | ((m_sequenceNumber & 0x0F00U) >> 8));
        i.WriteU8(m_sequenceNumber & 0x00FFU);
    }
}

uint32_t
NrPdcpHeader::Deserialize(Buffer::Iterator start)
{
    Buffer::Iterator i = start;
    uint8_t byte_1 = i.ReadU8();
    m_dcBit = (byte_1 & 0x80U) >> 7;
    // For now, we just support DATA PDUs
    NS_ASSERT(m_dcBit == DATA_PDU);

    if (m_snBits >= 18 || ((byte_1 & 0x40U) != 0))
    {
        m_snBits = 18;
        uint8_t byte_2 = i.ReadU8();
        uint8_t byte_3 = i.ReadU8();
        m_sequenceNumber =
            (static_cast<uint32_t>(byte_1 & 0x03U) << 16) | (static_cast<uint32_t>(byte_2) << 8) |
            static_cast<uint32_t>(byte_3);
    }
    else
    {
        m_snBits = 12;
        uint8_t byte_2 = i.ReadU8();
        m_sequenceNumber = ((byte_1 & 0x0FU) << 8) | byte_2;
    }

    return GetSerializedSize();
}

}; // namespace ns3
