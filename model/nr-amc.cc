// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#include "nr-amc.h"

#include "lena-error-model.h"
#include "nr-error-model.h"
#include "nr-lte-mi-error-model.h"

#include "ns3/double.h"
#include "ns3/enum.h"
#include "ns3/log.h"
#include "ns3/math.h"
#include "ns3/nr-spectrum-value-helper.h"
#include "ns3/object-factory.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <utility>

namespace ns3
{

namespace
{

/**
 * @brief Extract the PRBs of a single subband from a wideband MIMO SINR matrix.
 *
 * Per 3GPP TS 38.214 Sec. 5.2.1.4 and 5.2.2.5, subband @p sbIndex starts at PRB
 * @p sbIndex * @p subbandSize and spans up to @p subbandSize PRBs, clamped to the
 * carrier bandwidth so exact-multiple bandwidths retain a full last subband and
 * non-multiple bandwidths extract the trailing partial PRBs.
 *
 * @param sbIndex Zero-based subband index.
 * @param subbandSize Configured nominal subband size in PRBs (must be > 0).
 * @param sinrMat Wideband MIMO SINR matrix (rank x nRbs).
 * @return Compact MIMO SINR matrix (rank x sbRbs) containing only this subband's PRBs.
 */
NrSinrMatrix
ExtractSubbandSlice(size_t sbIndex, size_t subbandSize, const NrSinrMatrix& sinrMat)
{
    NS_ABORT_MSG_IF(subbandSize == 0, "Subband size must be greater than zero");
    const auto rank = static_cast<uint8_t>(sinrMat.GetNumRows());
    const size_t nRbs = sinrMat.GetNumCols();
    const size_t startRb = sbIndex * subbandSize;
    if (startRb >= nRbs)
    {
        return NrSinrMatrix(rank, 0);
    }
    const size_t endRb = std::min(startRb + subbandSize, nRbs);
    const size_t sbRbs = endRb - startRb;
    NrSinrMatrix sinrSb(rank, sbRbs);
    for (uint8_t r = 0; r < rank; ++r)
    {
        for (size_t iRb = 0; iRb < sbRbs; ++iRb)
        {
            sinrSb(r, iRb) = sinrMat(r, startRb + iRb);
        }
    }
    return sinrSb;
}

} // namespace

NS_LOG_COMPONENT_DEFINE("NrAmc");
NS_OBJECT_ENSURE_REGISTERED(NrAmc);

NrAmc::NrAmc()
{
    NS_LOG_INFO("Initialize AMC module");
}

NrAmc::~NrAmc()
{
}

void
NrAmc::SetDlMode()
{
    NS_LOG_FUNCTION(this);
    m_emMode = NrErrorModel::DL;
}

void
NrAmc::SetUlMode()
{
    NS_LOG_FUNCTION(this);
    m_emMode = NrErrorModel::UL;
}

TypeId
NrAmc::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrAmc")
            .SetParent<Object>()
            .AddAttribute("NumRefScPerRb",
                          "Number of Subcarriers carrying Reference Signals per RB",
                          UintegerValue(1),
                          MakeUintegerAccessor(&NrAmc::SetNumRefScPerRb, &NrAmc::GetNumRefScPerRb),
                          MakeUintegerChecker<uint8_t>(0, 12))
            .AddAttribute("AmcModel",
                          "AMC model used to assign CQI",
                          EnumValue(NrAmc::ErrorModel),
                          MakeEnumAccessor<AmcModel>(&NrAmc::SetAmcModel, &NrAmc::GetAmcModel),
                          MakeEnumChecker(NrAmc::ErrorModel,
                                          "ErrorModel",
                                          NrAmc::ShannonModel,
                                          "ShannonModel"))
            .AddAttribute("ErrorModelType",
                          "Type of the Error Model to use when AmcModel is set to ErrorModel. "
                          "This parameter has to match the ErrorModelType in nr-spectrum-model,"
                          "because they need to refer to same MCS tables and indexes",
                          TypeIdValue(NrLteMiErrorModel::GetTypeId()),
                          MakeTypeIdAccessor(&NrAmc::SetErrorModelType, &NrAmc::GetErrorModelType),
                          MakeTypeIdChecker())
            .AddConstructor<NrAmc>();
    return tid;
}

uint8_t
NrAmc::GetMcsFromCqi(uint8_t cqi) const
{
    NS_LOG_FUNCTION(cqi);
    NS_ASSERT_MSG(cqi >= 0 && cqi <= 15, "CQI must be in [0..15] = " << cqi);

    if (m_cachedCqiToMcsMap.find(cqi) == m_cachedCqiToMcsMap.end())
    {
        double spectralEfficiency = m_errorModel->GetSpectralEfficiencyForCqi(cqi);
        uint8_t mcs = 0;

        while ((mcs < m_errorModel->GetMaxMcs()) &&
               (m_errorModel->GetSpectralEfficiencyForMcs(mcs + 1) <= spectralEfficiency))
        {
            ++mcs;
        }
        NS_LOG_LOGIC("mcs = " << mcs);
        m_cachedCqiToMcsMap[cqi] = mcs;
    }

    return m_cachedCqiToMcsMap.at(cqi);
}

uint8_t
NrAmc::GetNumRefScPerRb() const
{
    NS_LOG_FUNCTION(this);
    return m_numRefScPerRb;
}

void
NrAmc::SetNumRefScPerRb(uint8_t nref)
{
    NS_LOG_FUNCTION(this);
    m_numRefScPerRb = nref;
}

uint32_t
NrAmc::CalculateTbSize(uint8_t mcs, uint8_t rank, uint32_t nprb) const
{
    NS_LOG_FUNCTION(this << static_cast<uint32_t>(mcs));

    NS_ASSERT_MSG(mcs <= m_errorModel->GetMaxMcs(),
                  "MCS=" << static_cast<uint32_t>(mcs) << " while maximum MCS is "
                         << static_cast<uint32_t>(m_errorModel->GetMaxMcs()));

    uint32_t payloadSize = GetPayloadSize(mcs, rank, nprb);
    uint32_t tbSize = payloadSize;

    if (m_errorModelType != LenaErrorModel::GetTypeId())
    {
        if (payloadSize >= m_crcLen)
        {
            tbSize =
                payloadSize - m_crcLen; // subtract parity bits of m_crcLen used in transport block
        }
        uint32_t cbSize =
            m_errorModel->GetMaxCbSize(payloadSize,
                                       mcs); // max size of a code block (including m_crcLen)
        if (tbSize > cbSize)                 // segmentation of the transport block occurs
        {
            // TS 38.212 Section 5.2.2: the number of code blocks is
            // C = ceil(B / (Kcb - L)); the division must be carried out in
            // real arithmetic, as integer division truncates before ceil.
            double C = std::ceil(static_cast<double>(tbSize) / cbSize);
            tbSize = payloadSize - static_cast<uint32_t>(
                                       C * m_crcLen); // subtract bits of m_crcLen used in code
                                                      // blocks, in case of code block segmentation
        }
    }

    NS_LOG_INFO(" mcs:" << (unsigned)mcs << " TB size:" << tbSize);

    return tbSize;
}

uint32_t
NrAmc::GetPayloadSize(uint8_t mcs, uint8_t rank, uint32_t nprb) const
{
    return m_errorModel->GetPayloadSize(NrSpectrumValueHelper::SUBCARRIERS_PER_RB -
                                            GetNumRefScPerRb(),
                                        mcs,
                                        rank,
                                        nprb,
                                        m_emMode);
}

uint8_t
NrAmc::CreateCqiFeedbackSiso(const SpectrumValue& sinr, uint8_t& mcs) const
{
    NS_LOG_FUNCTION(this);

    // produces a single CQI/MCS value

    // std::vector<int> cqi;
    uint8_t cqi = 0;
    double seAvg = 0;

    Values::const_iterator it;
    if (m_amcModel == ShannonModel)
    {
        // use shannon model
        double m_ber = GetBer(); // Shannon based model reference BER
        uint32_t rbNum = 0;
        for (it = sinr.ConstValuesBegin(); it != sinr.ConstValuesEnd(); it++)
        {
            double sinr_ = (*it);
            if (sinr_ == 0.0)
            {
                // cqi.push_back (-1); // SINR == 0 (linear units) means no signal in this RB
            }
            else
            {
                auto s = GetSpectralEfficiencyForSinr(sinr_);
                seAvg += s;

                int cqi_ = GetCqiFromSpectralEfficiency(s);
                rbNum++;

                NS_LOG_LOGIC(" PRB =" << sinr.GetSpectrumModel()->GetNumBands() << ", sinr = "
                                      << sinr_ << " (=" << 10 * std::log10(sinr_) << " dB)"
                                      << ", spectral efficiency =" << s << ", CQI = " << cqi_
                                      << ", BER = " << m_ber);
                // cqi.push_back (cqi_);
            }
        }
        if (rbNum != 0)
        {
            seAvg /= rbNum;
        }
        cqi = GetCqiFromSpectralEfficiency(seAvg); // ceil (cqiAvg);
        mcs = GetMcsFromSpectralEfficiency(seAvg); // ceil(mcsAvg);
    }
    else if (m_amcModel == ErrorModel)
    {
        std::vector<int> rbMap;
        int rbId = 0;
        for (it = sinr.ConstValuesBegin(); it != sinr.ConstValuesEnd(); it++)
        {
            if (*it != 0.0)
            {
                rbMap.push_back(rbId);
            }
            rbId += 1;
        }

        mcs = 0;
        if (rbMap.empty())
        {
            return 0;
        }

        Ptr<NrErrorModelOutput> output;
        while (mcs <= m_errorModel->GetMaxMcs())
        {
            uint8_t rank = 1; // This function is SISO only
            auto tbSize = CalculateTbSize(mcs, rank, rbMap.size());
            output = m_errorModel->GetTbDecodificationStats(sinr,
                                                            rbMap,
                                                            tbSize,
                                                            mcs,
                                                            NrErrorModel::NrErrorModelHistory());
            if (output->m_tbler > 0.1)
            {
                break;
            }
            mcs++;
        }

        if (mcs == 0)
        {
            // Even MCS 0 exceeds target BLER: report CQI 0 ("out of range") per
            // 3GPP TS 38.214 Sec. 5.2.2.1.
            cqi = 0;
        }
        else
        {
            mcs--;
            cqi = GetWbCqiFromMcs(mcs);
        }
        NS_LOG_DEBUG(this << "\t MCS " << (uint16_t)mcs << "-> CQI " << +cqi);
    }
    return cqi;
}

uint8_t
NrAmc::GetCqiFromSpectralEfficiency(double s) const
{
    NS_LOG_FUNCTION(s);
    NS_ASSERT_MSG(s >= 0.0, "negative spectral efficiency = " << s);
    uint8_t cqi = 0;
    while ((cqi < 15) && (m_errorModel->GetSpectralEfficiencyForCqi(cqi + 1) < s))
    {
        ++cqi;
    }
    NS_LOG_LOGIC("cqi = " << cqi);
    return cqi;
}

uint8_t
NrAmc::GetMcsFromSpectralEfficiency(double s) const
{
    NS_LOG_FUNCTION(s);
    NS_ASSERT_MSG(s >= 0.0, "negative spectral efficiency = " << s);
    uint8_t mcs = 0;
    while ((mcs < m_errorModel->GetMaxMcs()) &&
           (m_errorModel->GetSpectralEfficiencyForMcs(mcs + 1) < s))
    {
        ++mcs;
    }
    NS_LOG_LOGIC("cqi = " << mcs);
    return mcs;
}

uint32_t
NrAmc::GetMaxMcs() const
{
    NS_LOG_FUNCTION(this);
    return m_errorModel->GetMaxMcs();
}

void
NrAmc::SetAmcModel(NrAmc::AmcModel m)
{
    NS_LOG_FUNCTION(this);
    m_amcModel = m;
}

NrAmc::AmcModel
NrAmc::GetAmcModel() const
{
    NS_LOG_FUNCTION(this);
    return m_amcModel;
}

void
NrAmc::SetErrorModelType(const TypeId& type)
{
    NS_LOG_FUNCTION(this);
    ObjectFactory factory;
    m_errorModelType = type;

    factory.SetTypeId(m_errorModelType);
    m_errorModel = DynamicCast<NrErrorModel>(factory.Create());
    NS_ASSERT(m_errorModel != nullptr);
    m_cachedCqiToMcsMap.clear(); // clear stale cache
}

TypeId
NrAmc::GetErrorModelType() const
{
    NS_LOG_FUNCTION(this);
    return m_errorModelType;
}

double
NrAmc::GetBer() const
{
    NS_LOG_FUNCTION(this);
    if (GetErrorModelType() == NrLteMiErrorModel::GetTypeId() ||
        GetErrorModelType() == LenaErrorModel::GetTypeId())
    {
        return 0.00005; // Value for LTE error model
    }
    else
    {
        return 0.00001; // Value for NR error model
    }
}

NrAmc::McsParams
NrAmc::GetMaxMcsParams(const NrSinrMatrix& sinrMat, size_t subbandSize) const
{
    NS_ABORT_MSG_IF(subbandSize == 0, "Subband size must be greater than zero");

    auto selectMcsAndCqi = [this](const NrSinrMatrix& mat) -> std::pair<uint8_t, uint8_t> {
        switch (m_amcModel)
        {
        case ShannonModel:
            NS_ABORT_MSG("ShannonModel is not yet supported");
            break;
        case ErrorModel: {
            uint8_t mcs = 0;
            const uint8_t maxMcs = m_errorModel->GetMaxMcs();
            while (mcs <= maxMcs)
            {
                // TODO: Change target TBLER from default 0.1 when using MCS table 3
                if (CalcTblerForMimoMatrix(mcs, mat) > 0.1)
                {
                    break;
                }
                mcs++;
            }
            if (mcs == 0)
            {
                // MCS 0 exceeds target BLER (or no active RBs): report CQI 0 ("out of range")
                // per 3GPP TS 38.214 Sec. 5.2.2.1.
                return {0, 0};
            }
            mcs--;
            return {mcs, GetWbCqiFromMcs(mcs)};
        }
        default:
            NS_ABORT_MSG("AMC model not supported");
            break;
        }
        return {0, 0};
    };

    const auto [wbMcs, wbCqi] = selectMcsAndCqi(sinrMat);

    const auto nRbs = sinrMat.GetNumRbs();
    const auto nSbs = (nRbs + subbandSize - 1) / subbandSize;
    std::vector<uint8_t> sbCqis(nSbs, 0);
    for (size_t i = 0; i < nSbs; ++i)
    {
        auto sinrSb = ExtractSubbandSlice(i, subbandSize, sinrMat);
        sbCqis[i] = selectMcsAndCqi(sinrSb).second;
    }

    auto tbSize = CalcTbSizeForMimoMatrix(wbMcs, sinrMat);
    return McsParams{wbMcs, wbCqi, sbCqis, tbSize};
}

std::vector<uint8_t>
NrAmc::GetSbMcs(const size_t subbandSize, const NrSinrMatrix& sinrMat) const
{
    NS_ABORT_MSG_IF(subbandSize == 0, "Subband size must be greater than zero");
    auto nRbs = sinrMat.GetNumRbs();
    auto nSbs = (nRbs + subbandSize - 1) / subbandSize;
    auto sbMcs = std::vector<uint8_t>(nSbs, 0);

    for (size_t i = 0; i < sbMcs.size(); i++)
    {
        auto sinrSb = ExtractSubbandSlice(i, subbandSize, sinrMat);
        sbMcs[i] = GetMcs(sinrSb);
    }
    return sbMcs;
}

NrSinrMatrix
NrAmc::ExtractSbFromMat(const uint8_t sbIndex,
                        const size_t subbandSize,
                        const NrSinrMatrix& sinrMat) const
{
    return ExtractSubbandSlice(sbIndex, subbandSize, sinrMat);
}

NrSinrMatrix
NrAmc::CreateSinrMatForSb(const NrSinrMatrix& avgSinrSb, const NrSinrMatrix& sinrMat) const
{
    auto sbSinrMat = DoubleMatrixArray{sinrMat.GetNumRows(), sinrMat.GetNumCols()};
    for (size_t iRb = 0; iRb < sinrMat.GetNumCols(); iRb++)
    {
        for (size_t layer = 0; layer < sinrMat.GetNumRows(); layer++)
        {
            sbSinrMat(layer, iRb) = avgSinrSb(layer, 0);
        }
    }

    return NrSinrMatrix{sbSinrMat};
}

uint8_t
NrAmc::GetMcs(const NrSinrMatrix& sinrMat) const
{
    auto mcs = uint8_t{0};
    switch (m_amcModel)
    {
    case ShannonModel:
        NS_ABORT_MSG("ShannonModel is not yet supported");
        break;
    case ErrorModel:
        mcs = GetMaxMcsForErrorModel(sinrMat);
        break;
    default:
        NS_ABORT_MSG("AMC model not supported");
        break;
    }
    return mcs;
}

uint8_t
NrAmc::GetMaxMcsForErrorModel(const NrSinrMatrix& sinrMat) const
{
    auto mcs = uint8_t{0};
    while (mcs <= m_errorModel->GetMaxMcs())
    {
        auto tbler = CalcTblerForMimoMatrix(mcs, sinrMat);
        // TODO: Change target TBLER from default 0.1 when using MCS table 3
        if (tbler > 0.1)
        {
            break;
        }
        // The current configuration produces a sufficiently low TBLER, try next value
        mcs++;
    }
    if (mcs > 0)
    {
        // The loop exited because the MCS exceeded max MCS or because of high TBLER. Reduce MCS
        mcs--;
    }

    return mcs;
}

uint8_t
NrAmc::GetWbCqiFromMcs(uint8_t mcs) const
{
    // Map a passing MCS (including MCS 0 when BLER <= 0.1) to CQI per 3GPP TS 38.214 Sec. 5.2.2.1.
    // Callers report CQI 0 directly when MCS 0 fails (out of range).
    auto cqi = uint8_t{0};
    if (mcs == m_errorModel->GetMaxMcs())
    {
        // TODO: define constant for max CQI
        cqi = 15;
    }
    else
    {
        auto s = m_errorModel->GetSpectralEfficiencyForMcs(mcs);
        // TODO: define constant for max CQI
        while ((cqi < 15) && (m_errorModel->GetSpectralEfficiencyForCqi(cqi + 1) <= s))
        {
            ++cqi;
        }
    }
    return cqi;
}

double
NrAmc::CalcTblerForMimoMatrix(uint8_t mcs, const NrSinrMatrix& sinrMat) const
{
    auto rank = sinrMat.GetRank();

    // Create the RB map (indices of used RBs, i.e., indices of RBs where SINR is non-zero)
    std::vector<int> rbMap{}; // TODO: change type of rbMap from int to size_t
    int nRbs = static_cast<int>(sinrMat.GetNumRbs());
    for (int rbIdx = 0; rbIdx < nRbs; rbIdx++)
    {
        for (uint8_t r = 0; r < rank; ++r)
        {
            if (sinrMat(r, rbIdx) != 0.0)
            {
                rbMap.push_back(rbIdx);
                break;
            }
        }
    }

    if (rbMap.empty())
    {
        return 1.0;
    }

    auto dummyRnti = uint16_t{0};
    auto dummyCellId = uint16_t{0};
    auto duration = Time{1.0}; // Use an arbitrary non-zero time as the chunk duration
    auto mimoChunk = MimoSinrChunk{sinrMat, dummyRnti, dummyCellId, duration};
    auto mimoChunks = std::vector<MimoSinrChunk>{mimoChunk};

    auto nRbSyms = static_cast<uint32_t>(rbMap.size() * NR_AMC_NUM_SYMBOLS_DEFAULT);
    auto tbSize = CalculateTbSize(mcs, rank, nRbSyms);
    auto dummyHistory = NrErrorModel::NrErrorModelHistory{}; // Create empty HARQ history
    auto outputOfEm = m_errorModel->GetTbDecodificationStatsMimo(mimoChunks,
                                                                 rbMap,
                                                                 tbSize,
                                                                 mcs,
                                                                 rank,
                                                                 dummyHistory);
    return outputOfEm->m_tbler;
}

uint32_t
NrAmc::CalcTbSizeForMimoMatrix(uint8_t mcs, const NrSinrMatrix& sinrMat) const
{
    const auto rank = sinrMat.GetRank();
    const size_t totalRbs = sinrMat.GetNumRbs();
    size_t nRbs = 0;
    for (size_t rbIdx = 0; rbIdx < totalRbs; ++rbIdx)
    {
        for (uint8_t r = 0; r < rank; ++r)
        {
            if (sinrMat(r, rbIdx) != 0.0)
            {
                ++nRbs;
                break;
            }
        }
    }
    auto nRbSyms = static_cast<uint32_t>(nRbs * NR_AMC_NUM_SYMBOLS_DEFAULT);
    return CalculateTbSize(mcs, rank, nRbSyms);
}

double
NrAmc::GetSpectralEfficiencyForSinr(double sinr) const
{
    /*
     * Compute the spectral efficiency from the SINR
     *                                        SINR
     * spectralEfficiency = log2 (1 + -------------------- )
     *                                    -ln(5*BER)/1.5
     * NB: SINR must be expressed in linear units
     */
    double s = log2(1 + (sinr / ((-std::log(5.0 * GetBer())) / 1.5)));
    return s;
}

double
NrAmc::GetSinrFromSpectralEfficiency(double spectralEff) const
{
    /*
     * Compute the spectral efficiency from the SINR
     * SINR = ((2^spectralEff)-1) * -ln(5*BER)/1.5
     * NB: SINR must be expressed in linear units
     */
    double sinr = (pow(2, spectralEff) - 1) * (-std::log(5.0 * GetBer())) / 1.5;
    return sinr;
}

} // namespace ns3
