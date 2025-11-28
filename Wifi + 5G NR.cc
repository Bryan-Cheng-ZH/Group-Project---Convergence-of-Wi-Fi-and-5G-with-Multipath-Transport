#include "ns3/antenna-module.h"
#include "ns3/applications-module.h"
#include "ns3/config.h"
#include "ns3/core-module.h"
#include "ns3/csma-helper.h"
#include "ns3/double.h"
#include "ns3/flow-monitor-helper.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/internet-module.h"
#include "ns3/ipv4-flow-classifier.h"
#include "ns3/log.h"
#include "ns3/mobility-module.h"
#include "ns3/nr-module.h"
#include "ns3/packet-sink.h"
#include "ns3/ping-helper.h"
#include "ns3/ping.h"
#include "ns3/point-to-point-module.h"
#include "ns3/socket.h"
#include "ns3/tcp-socket-factory.h"
#include "ns3/wifi-module.h"

#include <cmath>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("ConvergenceTopology");

struct FlowSummary
{
    std::string name;
    bool valid{false};
    uint32_t txPackets{0};
    uint32_t rxPackets{0};
    uint32_t lostPackets{0};
    double throughputMbps{0.0};
    double availableBandwidthMbps{0.0};
    double averageDelayMs{0.0};
    double averageJitterMs{0.0};
    double packetLossPercent{0.0};
};

struct PingStats
{
    uint32_t samples{0};
    Time total{Seconds(0)};
    Time min{Seconds(0)};
    Time max{Seconds(0)};
    bool initialized{false};
};

struct LinkStatusTracker
{
    std::string name;
    Ptr<NetDevice> device;
    bool lastUp{false};
    bool initialized{false};
};

class MultipathStatsHelper
{
  public:
    void SetPathChangeCallback(
        std::function<void(const std::string&, const std::string&)> pathChangeCallback)
    {
        m_pathChangeCallback = std::move(pathChangeCallback);
    }

    void AddLinkTracker(const std::string& name, Ptr<NetDevice> device)
    {
        if (device != nullptr)
        {
            m_trackers.push_back({name, device, device->IsLinkUp(), true});
        }
    }

    void StartMonitoring(Time interval)
    {
        if (m_trackers.empty())
        {
            return;
        }
        m_monitorInterval = interval;
        Simulator::Schedule(m_monitorInterval, &MultipathStatsHelper::MonitorLinks, this);
    }

    void RecordPing(const std::string& pathId, Time rtt)
    {
        auto& entry = m_pingStats[pathId];
        if (!entry.initialized)
        {
            entry.min = rtt;
            entry.max = rtt;
            entry.initialized = true;
        }
        else
        {
            entry.min = std::min(entry.min, rtt);
            entry.max = std::max(entry.max, rtt);
        }
        entry.samples++;
        entry.total += rtt;
    }

    const std::map<std::string, PingStats>& GetPingStats() const
    {
        return m_pingStats;
    }

    const std::map<std::string, uint32_t>& GetInterruptionCounts() const
    {
        return m_interruptions;
    }

    uint32_t GetPathSwitches() const
    {
        return m_pathSwitches;
    }

    std::string GetActivePath() const
    {
        return m_activePath;
    }

    bool IsLinkUp(const std::string& name) const
    {
        for (const auto& tracker : m_trackers)
        {
            if (tracker.name == name)
            {
                return tracker.lastUp;
            }
        }
        return false;
    }

    void ForceActivePath(const std::string& path)
    {
        m_manualOverride = true;
        ChangeActivePath(path);
    }

    void RegisterSink(const std::string& name, Ptr<PacketSink> sink)
    {
        if (sink != nullptr)
        {
            PathSinkStats stats;
            stats.sink = sink;
            stats.lastBytes = sink->GetTotalRx();
            stats.lastSample = Simulator::Now();
            m_sinkStats[name] = stats;
        }
    }

    double GetEstimatedThroughputMbps(const std::string& name)
    {
        auto it = m_sinkStats.find(name);
        if (it == m_sinkStats.end() || it->second.sink == nullptr)
        {
            return 0.0;
        }

        uint64_t currentBytes = it->second.sink->GetTotalRx();
        Time now = Simulator::Now();
        double deltaT = (now - it->second.lastSample).GetSeconds();
        if (deltaT > 0.0)
        {
            uint64_t deltaBytes = currentBytes - it->second.lastBytes;
            it->second.lastThroughputMbps = (deltaBytes * 8.0) / deltaT / 1e6;
            it->second.lastBytes = currentBytes;
            it->second.lastSample = now;
        }
        return it->second.lastThroughputMbps;
    }

  private:
    void MonitorLinks()
    {
        bool wifiUp = false;
        bool nrUp = false;
        for (auto& tracker : m_trackers)
        {
            bool current = tracker.device->IsLinkUp();
            if (tracker.initialized && tracker.lastUp && !current)
            {
                m_interruptions[tracker.name]++;
            }
            tracker.lastUp = current;
            tracker.initialized = true;
            if (tracker.name == "WiFi")
            {
                wifiUp = current;
            }
            else if (tracker.name == "NR")
            {
                nrUp = current;
            }
        }

        bool currentAvailable =
            (m_activePath == "WiFi" && wifiUp) || (m_activePath == "NR" && nrUp);
        std::string desired = m_activePath;
        if (!m_manualOverride || !currentAvailable)
        {
            if (nrUp)
            {
                desired = "NR";
            }
            else if (wifiUp)
            {
                desired = "WiFi";
            }
            else
            {
                desired = "None";
            }
            if (!currentAvailable)
            {
                m_manualOverride = false;
            }
            ChangeActivePath(desired);
        }
        Simulator::Schedule(m_monitorInterval, &MultipathStatsHelper::MonitorLinks, this);
    }

    std::vector<LinkStatusTracker> m_trackers;
    std::map<std::string, PingStats> m_pingStats;
    std::map<std::string, uint32_t> m_interruptions;
    Time m_monitorInterval{MilliSeconds(100)};
    std::string m_activePath{"None"};
    uint32_t m_pathSwitches{0};
    std::function<void(const std::string&, const std::string&)> m_pathChangeCallback;
    bool m_manualOverride{false};
    struct PathSinkStats
    {
    Ptr<PacketSink> sink;
        uint64_t lastBytes{0};
        Time lastSample{Seconds(0)};
        double lastThroughputMbps{0.0};
    };
    std::map<std::string, PathSinkStats> m_sinkStats;

    void ChangeActivePath(const std::string& desired)
    {
        if (desired == m_activePath)
        {
            return;
        }
        std::string previous = m_activePath;
        if (m_activePath != "None")
        {
            ++m_pathSwitches;
        }
        m_activePath = desired;
        if (m_pathChangeCallback)
        {
            m_pathChangeCallback(previous, m_activePath);
        }
    }
};

void
PingRttTrace(MultipathStatsHelper* helper, std::string pathId, uint16_t /*seq*/, Time rtt)
{
    helper->RecordPing(pathId, rtt);
}

void
PacketSinkRxTrace(std::string name, Ptr<const Packet> packet, const Address& addr)
{
    if (InetSocketAddress::IsMatchingType(addr))
    {
        InetSocketAddress sender = InetSocketAddress::ConvertFrom(addr);
        std::cout << name << " sink received packet size=" << packet->GetSize()
                  << " from " << sender.GetIpv4() << ":" << sender.GetPort()
                  << " at t=" << Simulator::Now().GetSeconds() << "s" << std::endl;
    }
    else
    {
        std::cout << name << " sink received packet size=" << packet->GetSize()
                  << " from non-IPv4 address at t=" << Simulator::Now().GetSeconds()
                  << "s" << std::endl;
    }
}

void
SocketTxTrace(std::string name,
              Ptr<const Packet> packet,
              const Address& srcAddr,
              const Address& dstAddr)
{
    std::ostringstream srcStream;
    std::ostringstream dstStream;
    if (InetSocketAddress::IsMatchingType(srcAddr))
    {
        InetSocketAddress src = InetSocketAddress::ConvertFrom(srcAddr);
        srcStream << src.GetIpv4() << ":" << src.GetPort();
    }
    else
    {
        srcStream << "<non-IPv4>";
    }
    if (InetSocketAddress::IsMatchingType(dstAddr))
    {
        InetSocketAddress dst = InetSocketAddress::ConvertFrom(dstAddr);
        dstStream << dst.GetIpv4() << ":" << dst.GetPort();
    }
    else
    {
        dstStream << "<non-IPv4>";
    }

    std::cout << name << " client sent packet size=" << packet->GetSize()
              << " " << srcStream.str() << " -> " << dstStream.str()
              << " at t=" << Simulator::Now().GetSeconds() << "s" << std::endl;
}

class MptcpClient : public Application
{
  public:
    void SetNrPeer(const Address& peer)
    {
        m_nrPeer = peer;
    }

    void SetWifiPeer(const Address& peer)
    {
        m_wifiPeer = peer;
    }

    void SetWifiLocal(const Address& local)
    {
        m_wifiLocal = local;
    }

    void SetPacketSize(uint32_t size)
    {
        m_packetSize = size;
    }

    void SetInterval(Time interval)
    {
        m_interval = interval;
    }

    void SetActivePath(const std::string& path)
    {
        m_activePath = path;
    }

    std::string GetActivePath() const
    {
        return m_activePath;
    }

    void EnableTracing(bool enable)
    {
        m_enableTracing = enable;
    }

  private:
    void StartApplication() override
    {
        if (m_running)
        {
            return;
        }
        m_running = true;
        if (!m_nrPeer.IsInvalid())
        {
            m_nrSocket = Socket::CreateSocket(GetNode(), TcpSocketFactory::GetTypeId());
            m_nrSocket->Connect(m_nrPeer);
        }
        if (!m_wifiPeer.IsInvalid())
        {
            m_wifiSocket = Socket::CreateSocket(GetNode(), TcpSocketFactory::GetTypeId());
            if (!m_wifiLocal.IsInvalid())
            {
                m_wifiSocket->Bind(m_wifiLocal);
            }
            m_wifiSocket->Connect(m_wifiPeer);
        }
        SendPacket();
    }

    void StopApplication() override
    {
        m_running = false;
        if (m_sendEvent.IsPending())
        {
            Simulator::Cancel(m_sendEvent);
        }
        if (m_nrSocket != nullptr)
        {
            m_nrSocket->Close();
            m_nrSocket = nullptr;
        }
        if (m_wifiSocket != nullptr)
        {
            m_wifiSocket->Close();
            m_wifiSocket = nullptr;
        }
    }

    void ScheduleNextTx()
    {
        if (m_running)
        {
            m_sendEvent = Simulator::Schedule(m_interval, &MptcpClient::SendPacket, this);
        }
    }

    void SendPacket()
    {
        if (!m_running)
        {
            return;
        }
        Ptr<Socket> socket;
        Address dstAddr;
        std::string pathLabel = "NR";
        if (m_activePath == "WiFi" && m_wifiSocket != nullptr)
        {
            socket = m_wifiSocket;
            dstAddr = m_wifiPeer;
            pathLabel = "Wi-Fi";
        }
        else if (m_activePath == "NR" && m_nrSocket != nullptr)
        {
            socket = m_nrSocket;
            dstAddr = m_nrPeer;
            pathLabel = "NR";
        }
        else if (m_nrSocket != nullptr)
        {
            socket = m_nrSocket;
            dstAddr = m_nrPeer;
            pathLabel = "NR";
        }

        Ptr<Packet> packet = Create<Packet>(m_packetSize);
        if (socket != nullptr)
        {
            socket->Send(packet);
            if (m_enableTracing)
            {
                Address srcAddr;
                socket->GetSockName(srcAddr);
                SocketTxTrace(pathLabel, packet, srcAddr, dstAddr);
            }
        }
        ScheduleNextTx();
    }

    Ptr<Socket> m_nrSocket;
    Ptr<Socket> m_wifiSocket;
    Address m_nrPeer;
    Address m_wifiPeer;
    Address m_wifiLocal;
    EventId m_sendEvent;
    bool m_running{false};
    uint32_t m_packetSize{1200};
    Time m_interval{MilliSeconds(1)};
    std::string m_activePath{"NR"};
    bool m_enableTracing{false};
};

void
PeriodicPathSwitch(Ptr<MptcpClient> client, MultipathStatsHelper* helper, Time period)
{
    std::string current = client->GetActivePath();
    std::string next = (current == "NR") ? "WiFi" : "NR";
    if (next == "WiFi" && !helper->IsLinkUp("WiFi"))
    {
        next = helper->IsLinkUp("NR") ? "NR" : "None";
    }
    else if (next == "NR" && !helper->IsLinkUp("NR"))
    {
        next = helper->IsLinkUp("WiFi") ? "WiFi" : "None";
    }
    if (next != "None")
    {
        helper->ForceActivePath(next);
    }
    Simulator::Schedule(period, &PeriodicPathSwitch, client, helper, period);
}

double
ComputeAverageRttMs(const MultipathStatsHelper* helper, const std::string& pathId)
{
    const auto& pingStats = helper->GetPingStats();
    auto it = pingStats.find(pathId);
    if (it == pingStats.end() || it->second.samples == 0)
    {
        return std::numeric_limits<double>::infinity();
    }
    return (it->second.total.GetSeconds() / it->second.samples) * 1000.0;
}

void
AdaptivePathController(MultipathStatsHelper* helper,
                       Time interval,
                       double rttThresholdMs,
                       double wifiThroughputThresholdMbps)
{
    bool wifiUp = helper->IsLinkUp("WiFi");
    bool nrUp = helper->IsLinkUp("NR");
    std::string current = helper->GetActivePath();
    std::string desired = current;

    double wifiAvg = ComputeAverageRttMs(helper, "WiFi");
    bool haveWifiRtt = std::isfinite(wifiAvg);
    double nrAvg = ComputeAverageRttMs(helper, "NR");
    bool haveNrRtt = std::isfinite(nrAvg);
    double wifiThroughput = helper->GetEstimatedThroughputMbps("WiFi");
    double nrThroughput = helper->GetEstimatedThroughputMbps("NR");

    bool wifiCongested = (current == "WiFi") && wifiUp &&
                         (wifiThroughput < wifiThroughputThresholdMbps) && haveWifiRtt;
    bool wifiHealthy = wifiUp && (!haveWifiRtt || wifiAvg <= rttThresholdMs);
    bool nrHealthy = nrUp && (!haveNrRtt || nrAvg <= rttThresholdMs);

    if (wifiCongested && nrUp)
    {
        desired = "NR";
    }
    else if (wifiHealthy)
    {
        desired = "WiFi";
    }
    else if (nrHealthy || (nrUp && nrThroughput >= wifiThroughput))
    {
        desired = "NR";
    }
    else if (nrUp)
    {
        desired = "NR";
    }
    else if (wifiUp)
    {
        desired = "WiFi";
    }
    if (desired != "None" && (desired != current))
    {
        helper->ForceActivePath(desired);
    }
    Simulator::Schedule(interval,
                        &AdaptivePathController,
                        helper,
                        interval,
                        rttThresholdMs,
                        wifiThroughputThresholdMbps);
}

void
PeriodicSinkLogger(std::string name, Ptr<PacketSink> sink, Time interval)
{
    std::cout << name << " sink cumulative Rx=" << sink->GetTotalRx()
              << " bytes at t=" << Simulator::Now().GetSeconds() << "s" << std::endl;
    Simulator::Schedule(interval, &PeriodicSinkLogger, name, sink, interval);
}

FlowSummary
BuildFlowSummary(const std::string& name, const FlowMonitor::FlowStats& stats, Time simTime)
{
    FlowSummary summary;
    summary.name = name;
    summary.valid = true;
    summary.txPackets = stats.txPackets;
    summary.rxPackets = stats.rxPackets;
    summary.lostPackets = stats.lostPackets;

    double duration = (stats.timeLastRxPacket - stats.timeFirstTxPacket).GetSeconds();
    if (duration <= 0.0)
    {
        duration = simTime.GetSeconds();
    }
    if (duration <= 0.0)
    {
        duration = 1e-9;
    }

    summary.throughputMbps = (stats.rxBytes * 8.0) / duration / 1e6;
    summary.availableBandwidthMbps = summary.throughputMbps;
    if (stats.rxPackets > 0)
    {
        summary.averageDelayMs = stats.delaySum.GetSeconds() / stats.rxPackets * 1000.0;
        summary.averageJitterMs = stats.jitterSum.GetSeconds() / stats.rxPackets * 1000.0;
    }
    double totalPackets = stats.rxPackets + stats.lostPackets;
    if (totalPackets > 0)
    {
        summary.packetLossPercent = static_cast<double>(stats.lostPackets) / totalPackets * 100.0;
    }
    return summary;
}

void
PrintFlowSummary(const FlowSummary& summary)
{
    if (!summary.valid)
    {
        std::cout << "No flow statistics available for " << summary.name << std::endl;
        return;
    }

    std::cout << "Flow (" << summary.name << "):" << std::endl;
    std::cout << "  Throughput (Mbps): " << std::fixed << std::setprecision(3)
              << summary.throughputMbps << std::endl;
    std::cout << "  Available bandwidth (Mbps): " << summary.availableBandwidthMbps << std::endl;
    std::cout << "  Avg delay (ms): " << summary.averageDelayMs << std::endl;
    std::cout << "  Avg jitter (ms): " << summary.averageJitterMs << std::endl;
    std::cout << "  Packet loss (%): " << summary.packetLossPercent << std::endl;
    std::cout << "  Tx packets: " << summary.txPackets << ", Rx packets: " << summary.rxPackets
              << ", Lost packets: " << summary.lostPackets << std::endl;
}

int
main(int argc, char* argv[])
{
    Time simTime = Seconds(10.0);
    double wifiTxPower = 16.0; // dBm
    uint32_t wifiChannelWidth = 20; // MHz
    uint32_t wifiChannelNumber = 6; // 2.4 GHz channel number for legacy compatibility
    double wifiFixedRssDbm = -40.0;
    double nrCentralFrequency = 3.5e9; // Hz
    double nrBandwidth = 20e6; // Hz
    uint8_t nrNumerology = 1;
    double nrTxPower = 30.0; // dBm
    std::string nrScenario = "UMa";
    bool enablePcap = false;
    bool enableAppTracing = false;
    bool enableWifiLogging = false;
    MultipathStatsHelper statsHelper;
    double pathRotationPeriodSec = 0.0;
    bool enableAdaptiveSwitching = false;
    double adaptiveSwitchInterval = 0.5;
    double wifiRttThresholdMs = 100.0;
    double wifiThroughputThresholdMbps = 4.0;

    CommandLine cmd(__FILE__);
    cmd.AddValue("simTime", "Total duration of the simulation", simTime);
    cmd.AddValue("wifiTxPower", "Wi-Fi TX power level in dBm", wifiTxPower);
    cmd.AddValue("wifiChannelWidth", "Wi-Fi channel width in MHz", wifiChannelWidth);
    cmd.AddValue("wifiChannelNumber", "Wi-Fi channel number (HE/EHT index)", wifiChannelNumber);
    cmd.AddValue("nrCentralFrequency", "NR carrier center frequency (Hz)", nrCentralFrequency);
    cmd.AddValue("nrBandwidth", "NR carrier bandwidth (Hz)", nrBandwidth);
    cmd.AddValue("nrNumerology", "NR numerology index used by the single BWP", nrNumerology);
    cmd.AddValue("nrTxPower", "gNB transmit power in dBm", nrTxPower);
    cmd.AddValue("nrScenario",
                 "ThreeGppChannelHelper scenario id (e.g. UMa/UMi/RMa/Indoor)",
                 nrScenario);
    cmd.AddValue("pathRotationPeriod",
                 "If >0, force switching between NR/Wi-Fi every N seconds",
                 pathRotationPeriodSec);
    cmd.AddValue("enableAdaptiveSwitching",
                 "Enable adaptive switching based on Wi-Fi RTT threshold",
                 enableAdaptiveSwitching);
    cmd.AddValue("adaptiveSwitchInterval",
                 "Interval (s) between adaptive switching evaluations",
                 adaptiveSwitchInterval);
    cmd.AddValue("wifiRttThresholdMs",
                 "Wi-Fi RTT threshold (ms) below which Wi-Fi is preferred",
                 wifiRttThresholdMs);
    cmd.AddValue("wifiThroughputThresholdMbps",
                 "Wi-Fi throughput threshold (Mbps) used to infer congestion",
                 wifiThroughputThresholdMbps);
    cmd.AddValue("enablePcap", "Enable PCAP tracing on Wi-Fi interfaces", enablePcap);
    cmd.AddValue("enableAppTracing",
                 "Enable verbose TCP Tx/Rx tracing and periodic packet sink reports",
                 enableAppTracing);
    cmd.AddValue("enableWifiLogging",
                 "Enable Wi-Fi MAC/PHY logging components for debugging association",
                 enableWifiLogging);
    cmd.AddValue("wifiFixedRssDbm",
                 "Fixed RSS value (dBm) used by the Wi-Fi channel for connectivity testing",
                 wifiFixedRssDbm);
    cmd.Parse(argc, argv);

    Config::SetDefault("ns3::WifiRemoteStationManager::NonUnicastMode",
                       StringValue("DsssRate11Mbps"));


    Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
    Ptr<IdealBeamformingHelper> beamformingHelper = CreateObject<IdealBeamformingHelper>();
    beamformingHelper->SetAttribute("BeamformingMethod",
                                    TypeIdValue(DirectPathBeamforming::GetTypeId()));
    nrHelper->SetBeamformingHelper(beamformingHelper);
    Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
    nrHelper->SetEpcHelper(epcHelper);
    nrHelper->SetUeAntennaAttribute("NumRows", UintegerValue(1));
    nrHelper->SetUeAntennaAttribute("NumColumns", UintegerValue(1));
    nrHelper->SetUeAntennaAttribute("AntennaElement",
                                    PointerValue(CreateObject<IsotropicAntennaModel>()));
    nrHelper->SetGnbAntennaAttribute("NumRows", UintegerValue(1));
    nrHelper->SetGnbAntennaAttribute("NumColumns", UintegerValue(1));
    nrHelper->SetGnbAntennaAttribute("AntennaElement",
                                     PointerValue(CreateObject<IsotropicAntennaModel>()));
    CcBwpCreator::SimpleOperationBandConf nrBandConf(nrCentralFrequency, nrBandwidth, 1);
    auto nrBandInfo = nrHelper->CreateBandwidthParts({nrBandConf}, nrScenario, "Default", "ThreeGpp");
    double nrTotalBandwidth = nrBandInfo.first;
    (void)nrTotalBandwidth;
    BandwidthPartInfoPtrVector allBwps = nrBandInfo.second;

    Ptr<Node> pgw = epcHelper->GetPgwNode();

    NodeContainer ue;
    ue.Create(1);
    NodeContainer gnb;
    gnb.Create(1);
    NodeContainer ap;
    ap.Create(1);
    NodeContainer server;
    server.Create(1);

    InternetStackHelper internet;
    Ipv4StaticRoutingHelper ipv4Routing;
    Ipv4ListRoutingHelper listRouting;
    listRouting.Add(ipv4Routing, 0);
    internet.SetRoutingHelper(listRouting);
    internet.Install(ue);
    internet.Install(ap);
    internet.Install(server);

    Ptr<ListPositionAllocator> positions = CreateObject<ListPositionAllocator>();
    positions->Add(Vector(0.0, 0.0, 1.5)); // UE
    positions->Add(Vector(15.0, 0.0, 3.0)); // Wi-Fi AP
    positions->Add(Vector(0.0, 60.0, 20.0)); // gNB
    positions->Add(Vector(120.0, 0.0, 1.5)); // remote server

    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility.SetPositionAllocator(positions);
    mobility.Install(ue);
    mobility.Install(ap);
    mobility.Install(gnb);
    mobility.Install(server);

    Ptr<ConstantPositionMobilityModel> pgwMobility = pgw->GetObject<ConstantPositionMobilityModel>();
    if (pgwMobility == nullptr)
    {
        pgwMobility = CreateObject<ConstantPositionMobilityModel>();
        pgw->AggregateObject(pgwMobility);
    }
    pgwMobility->SetPosition(Vector(140.0, 0.0, 1.5));

    PointToPointHelper pgwToServer;
    pgwToServer.SetDeviceAttribute("DataRate", DataRateValue(DataRate("10Gb/s")));
    pgwToServer.SetChannelAttribute("Delay", TimeValue(MilliSeconds(2)));
    NetDeviceContainer pgwServerDevices = pgwToServer.Install(pgw, server.Get(0));
    Ipv4AddressHelper internetAddress;
    internetAddress.SetBase("1.0.0.0", "255.0.0.0");
    Ipv4InterfaceContainer pgwServerIfaces = internetAddress.Assign(pgwServerDevices);

    Ptr<Ipv4> serverIpv4 = server.Get(0)->GetObject<Ipv4>();
    NS_ABORT_MSG_IF(serverIpv4 == nullptr, "Server IPv4 stack not installed");
    Ptr<Ipv4StaticRouting> serverStaticRouting = ipv4Routing.GetStaticRouting(serverIpv4);
    NS_ABORT_MSG_IF(serverStaticRouting == nullptr, "Failed to get server static routing");
    int32_t serverInterfaceIndex =
        serverIpv4->GetInterfaceForDevice(pgwServerDevices.Get(1));
    NS_ABORT_MSG_IF(serverInterfaceIndex < 0, "Server interface not found");
    serverStaticRouting->SetDefaultRoute(
        pgwServerIfaces.GetAddress(0),
        static_cast<uint32_t>(serverInterfaceIndex));

    NetDeviceContainer gnbDevs = nrHelper->InstallGnbDevice(gnb, allBwps);
    NetDeviceContainer ueNrDevs = nrHelper->InstallUeDevice(ue, allBwps);

    Ptr<NrGnbPhy> gnbPhy = NrHelper::GetGnbPhy(gnbDevs.Get(0), 0);
    if (gnbPhy != nullptr)
    {
        gnbPhy->SetAttribute("Numerology", UintegerValue(nrNumerology));
        gnbPhy->SetAttribute("TxPower", DoubleValue(nrTxPower));
    }

    nrHelper->AttachToGnb(ueNrDevs.Get(0), gnbDevs.Get(0));

    Ipv4InterfaceContainer ueNrIfaces = epcHelper->AssignUeIpv4Address(ueNrDevs);
    Ipv4Address ueNrAddress = ueNrIfaces.GetAddress(0);

    Ptr<Ipv4> ueIpv4 = ue.Get(0)->GetObject<Ipv4>();
    NS_ABORT_MSG_IF(ueIpv4 == nullptr, "UE IPv4 stack not installed");
    Ptr<Ipv4StaticRouting> ueStaticRouting = ipv4Routing.GetStaticRouting(ueIpv4);
    NS_ABORT_MSG_IF(ueStaticRouting == nullptr, "Failed to get UE static routing");
    int32_t ueNrInterface = ueIpv4->GetInterfaceForDevice(ueNrDevs.Get(0));
    NS_ABORT_MSG_IF(ueNrInterface < 0, "UE NR interface missing");
    ueStaticRouting->SetDefaultRoute(epcHelper->GetUeDefaultGatewayAddress(),
                                     static_cast<uint32_t>(ueNrInterface));

    WifiHelper wifi;
    if (enableWifiLogging)
    {
        wifi.EnableLogComponents();
        LogComponentEnable("StaWifiMac", LOG_LEVEL_DEBUG);
        LogComponentEnable("ApWifiMac", LOG_LEVEL_DEBUG);
        LogComponentEnable("WifiDefaultAssocManager", LOG_LEVEL_DEBUG);
        LogComponentEnable("WifiPhy", LOG_LEVEL_DEBUG);
        LogComponentEnable("WifiRemoteStationManager", LOG_LEVEL_DEBUG);
        LogComponentEnable("WifiHelper", LOG_LEVEL_DEBUG);
    }
    wifi.SetStandard(WIFI_STANDARD_80211b);
    wifi.SetRemoteStationManager("ns3::ConstantRateWifiManager",
                                 "DataMode",
                                 StringValue("DsssRate11Mbps"),
                                 "ControlMode",
                                 StringValue("DsssRate11Mbps"));

    YansWifiChannelHelper channel;
    channel.SetPropagationDelay("ns3::ConstantSpeedPropagationDelayModel");
    channel.AddPropagationLoss("ns3::FixedRssLossModel", "Rss", DoubleValue(wifiFixedRssDbm));
    YansWifiPhyHelper phy;
    phy.SetChannel(channel.Create());
    phy.Set("RxGain", DoubleValue(0.0));
    phy.SetPcapDataLinkType(WifiPhyHelper::DLT_IEEE802_11_RADIO);
    phy.Set("TxPowerStart", DoubleValue(wifiTxPower));
    phy.Set("TxPowerEnd", DoubleValue(wifiTxPower));

    WifiMacHelper mac;
    Ssid ssid("wifi6-multipath");

    mac.SetType("ns3::StaWifiMac",
                "Ssid",
                SsidValue(ssid),
                "ActiveProbing",
                BooleanValue(true),
                "QosSupported",
                BooleanValue(false));
    NetDeviceContainer staDevice = wifi.Install(phy, mac, ue);

    mac.SetType("ns3::ApWifiMac",
                "Ssid",
                SsidValue(ssid),
                "QosSupported",
                BooleanValue(false));
    NetDeviceContainer apDevice = wifi.Install(phy, mac, ap);

    statsHelper.AddLinkTracker("NR", ueNrDevs.Get(0));
    statsHelper.AddLinkTracker("WiFi", staDevice.Get(0));
    statsHelper.StartMonitoring(MilliSeconds(50));

    if (enablePcap)
    {
        phy.EnablePcap("convergence-ue-wifi", staDevice, true);
        phy.EnablePcap("convergence-ap-wifi", apDevice, true);
    }

    Ipv4AddressHelper wifiAddress;
    wifiAddress.SetBase("10.0.0.0", "255.255.255.0");
    NetDeviceContainer wifiDevices;
    wifiDevices.Add(apDevice.Get(0));
    wifiDevices.Add(staDevice.Get(0));
    Ipv4InterfaceContainer wifiIfaces = wifiAddress.Assign(wifiDevices);
    Ipv4Address apWifiAddress = wifiIfaces.GetAddress(0);
    Ipv4Address ueWifiAddress = wifiIfaces.GetAddress(1);

    Ipv4AddressHelper backhaulAddress;
    backhaulAddress.SetBase("20.0.0.0", "255.255.255.0");
    PointToPointHelper apServerLink;
    apServerLink.SetDeviceAttribute("DataRate", DataRateValue(DataRate("1Gb/s")));
    apServerLink.SetChannelAttribute("Delay", TimeValue(MilliSeconds(1)));
    NetDeviceContainer apServerDevices = apServerLink.Install(ap.Get(0), server.Get(0));
    Ipv4InterfaceContainer backhaulIfaces = backhaulAddress.Assign(apServerDevices);
    Ipv4Address apBackhaulAddress = backhaulIfaces.GetAddress(0);
    Ipv4Address serverBackhaulAddress = backhaulIfaces.GetAddress(1);
    if (enablePcap)
    {
        apServerLink.EnablePcap("convergence-backhaul-ap", apServerDevices.Get(0), true);
        apServerLink.EnablePcap("convergence-backhaul-server", apServerDevices.Get(1), true);
    }

    Ptr<Ipv4> apIpv4 = ap.Get(0)->GetObject<Ipv4>();
    Ptr<Ipv4StaticRouting> apStaticRouting = ipv4Routing.GetStaticRouting(apIpv4);
    NS_ABORT_MSG_IF(apStaticRouting == nullptr, "Failed to get AP static routing");
    apIpv4->SetAttribute("IpForward", BooleanValue(true));
    uint32_t apBackhaulInterface = apIpv4->GetInterfaceForDevice(apServerDevices.Get(0));
    apStaticRouting->SetDefaultRoute(serverBackhaulAddress, apBackhaulInterface);

    int32_t serverBackhaulInterface = serverIpv4->GetInterfaceForDevice(apServerDevices.Get(1));
    NS_ABORT_MSG_IF(serverBackhaulInterface < 0, "Server backhaul interface missing");
    serverStaticRouting->AddNetworkRouteTo(Ipv4Address("10.0.0.0"),
                                           Ipv4Mask("255.255.255.0"),
                                           apBackhaulAddress,
                                           static_cast<uint32_t>(serverBackhaulInterface));

    int32_t ueWifiInterface = ueIpv4->GetInterfaceForDevice(staDevice.Get(0));
    NS_ABORT_MSG_IF(ueWifiInterface < 0, "UE Wi-Fi interface missing");
    ueStaticRouting->AddHostRouteTo(serverBackhaulAddress,
                                    apWifiAddress,
                                    static_cast<uint32_t>(ueWifiInterface));



    uint16_t nrPort = 5000;
    uint16_t wifiPort = 6000;

    NrEpsBearer defaultBearer(NrEpsBearer::NGBR_VIDEO_TCP_DEFAULT);
    Ptr<NrQosRule> defaultRule = Create<NrQosRule>();
    NrQosRule::PacketFilter nrFilter;
    nrFilter.localPortStart = nrPort;
    nrFilter.localPortEnd = nrPort;
    defaultRule->Add(nrFilter);
    nrHelper->ActivateDedicatedEpsBearer(ueNrDevs.Get(0), defaultBearer, defaultRule);

    PacketSinkHelper nrSink("ns3::TcpSocketFactory",
                            InetSocketAddress(Ipv4Address::GetAny(), nrPort));
    PacketSinkHelper wifiSink("ns3::TcpSocketFactory",
                              InetSocketAddress(Ipv4Address::GetAny(), wifiPort));
    ApplicationContainer sinkApps;
    ApplicationContainer nrSinkApp = nrSink.Install(ue.Get(0));
    ApplicationContainer wifiSinkApp = wifiSink.Install(ue.Get(0));
    sinkApps.Add(nrSinkApp);
    sinkApps.Add(wifiSinkApp);

    Ptr<MptcpClient> mptcpClient = CreateObject<MptcpClient>();
    mptcpClient->SetNrPeer(InetSocketAddress(ueNrAddress, nrPort));
    mptcpClient->SetWifiPeer(InetSocketAddress(ueWifiAddress, wifiPort));
    mptcpClient->SetWifiLocal(InetSocketAddress(serverBackhaulAddress, 0));
    mptcpClient->SetPacketSize(1200);
    mptcpClient->SetInterval(MilliSeconds(1));
    server.Get(0)->AddApplication(mptcpClient);
    statsHelper.SetPathChangeCallback(
        [mptcpClient](const std::string& /*from*/, const std::string& to) {
            if (!to.empty() && to != "None")
            {
                mptcpClient->SetActivePath(to);
            }
        });
    statsHelper.ForceActivePath("NR");
    if (enableAdaptiveSwitching)
    {
        Simulator::Schedule(Seconds(adaptiveSwitchInterval),
                            &AdaptivePathController,
                            &statsHelper,
                            Seconds(adaptiveSwitchInterval),
                            wifiRttThresholdMs,
                            wifiThroughputThresholdMbps);
    }
    else if (pathRotationPeriodSec > 0.0)
    {
        Simulator::Schedule(Seconds(pathRotationPeriodSec),
                            &PeriodicPathSwitch,
                            mptcpClient,
                            &statsHelper,
                            Seconds(pathRotationPeriodSec));
    }

    Ptr<PacketSink> nrSinkPtr = nrSinkApp.Get(0)->GetObject<PacketSink>();
    Ptr<PacketSink> wifiSinkPtr = wifiSinkApp.Get(0)->GetObject<PacketSink>();
    statsHelper.RegisterSink("NR", nrSinkPtr);
    statsHelper.RegisterSink("WiFi", wifiSinkPtr);
    if (enableAppTracing)
    {
        nrSinkApp.Get(0)->TraceConnectWithoutContext(
            "Rx",
            MakeBoundCallback(&PacketSinkRxTrace, std::string("NR")));
        wifiSinkApp.Get(0)->TraceConnectWithoutContext(
            "Rx",
            MakeBoundCallback(&PacketSinkRxTrace, std::string("Wi-Fi")));
        mptcpClient->EnableTracing(true);
        Simulator::Schedule(Seconds(1.0),
                            &PeriodicSinkLogger,
                            std::string("Wi-Fi"),
                            wifiSinkPtr,
                            Seconds(1.0));
        Simulator::Schedule(Seconds(1.0),
                            &PeriodicSinkLogger,
                            std::string("NR"),
                            nrSinkPtr,
                            Seconds(1.0));
    }

    PingHelper wifiPing;
    wifiPing.SetAttribute("Destination", AddressValue(ueWifiAddress));
    wifiPing.SetAttribute("InterfaceAddress", AddressValue(serverBackhaulAddress));
    wifiPing.SetAttribute("VerboseMode", EnumValue(Ping::VerboseMode::SILENT));
    wifiPing.SetAttribute("Interval", TimeValue(Seconds(0.5)));
    wifiPing.SetAttribute("Size", UintegerValue(64));
    ApplicationContainer wifiPingApp = wifiPing.Install(server.Get(0));
    PingHelper nrPing;
    nrPing.SetAttribute("Destination", AddressValue(ueNrAddress));
    nrPing.SetAttribute("InterfaceAddress", AddressValue(serverBackhaulAddress));
    nrPing.SetAttribute("VerboseMode", EnumValue(Ping::VerboseMode::SILENT));
    nrPing.SetAttribute("Interval", TimeValue(Seconds(0.5)));
    nrPing.SetAttribute("Size", UintegerValue(64));
    ApplicationContainer nrPingApp = nrPing.Install(server.Get(0));
    Ptr<Ping> wifiPingPtr = wifiPingApp.Get(0)->GetObject<Ping>();
    Ptr<Ping> nrPingPtr = nrPingApp.Get(0)->GetObject<Ping>();
    if (wifiPingPtr != nullptr)
    {
        wifiPingPtr->TraceConnectWithoutContext(
            "Rtt",
            MakeBoundCallback(&PingRttTrace, &statsHelper, std::string("WiFi")));
    }
    if (nrPingPtr != nullptr)
    {
        nrPingPtr->TraceConnectWithoutContext(
            "Rtt",
            MakeBoundCallback(&PingRttTrace, &statsHelper, std::string("NR")));
    }

    FlowMonitorHelper flowmonHelper;
    Ptr<FlowMonitor> monitor = flowmonHelper.InstallAll();

    AsciiTraceHelper ascii;
    Ptr<OutputStreamWrapper> routingStream = ascii.CreateFileStream("routing-tables.log");
    Ipv4RoutingHelper::PrintRoutingTableAt(Seconds(0.8), server.Get(0), routingStream);
    Ipv4RoutingHelper::PrintRoutingTableAt(Seconds(0.8), ap.Get(0), routingStream);
    Ipv4RoutingHelper::PrintRoutingTableAt(Seconds(0.8), ue.Get(0), routingStream);

    sinkApps.Start(Seconds(0.5));
    mptcpClient->SetStartTime(Seconds(0.6));
    wifiPingApp.Start(Seconds(1.0));
    nrPingApp.Start(Seconds(1.0));
    wifiPingApp.Stop(simTime);
    nrPingApp.Stop(simTime);
    mptcpClient->SetStopTime(simTime);

    NS_LOG_UNCOND("UE NR IP: " << ueNrAddress);
    NS_LOG_UNCOND("UE Wi-Fi IP: " << ueWifiAddress);
    NS_LOG_UNCOND("Server IP: " << pgwServerIfaces.GetAddress(1));

    Simulator::Stop(simTime);
    Simulator::Run();

    monitor->CheckForLostPackets();
    Ptr<Ipv4FlowClassifier> classifier =
        DynamicCast<Ipv4FlowClassifier>(flowmonHelper.GetClassifier());

    std::cout << "NR sink total Rx bytes: " << nrSinkPtr->GetTotalRx() << std::endl;
    std::cout << "Wi-Fi sink total Rx bytes: " << wifiSinkPtr->GetTotalRx() << std::endl;

    FlowSummary nrFlow;
    nrFlow.name = "NR";
    FlowSummary wifiFlow;
    wifiFlow.name = "WiFi";
    std::vector<std::pair<Ipv4FlowClassifier::FiveTuple, FlowMonitor::FlowStats>> nrCandidates;
    std::vector<std::pair<Ipv4FlowClassifier::FiveTuple, FlowMonitor::FlowStats>> wifiCandidates;

    if (classifier != nullptr)
    {
        for (const auto& entry : monitor->GetFlowStats())
        {
            Ipv4FlowClassifier::FiveTuple tuple = classifier->FindFlow(entry.first);
            std::cout << "Observed flow -> dest " << tuple.destinationAddress
                      << " port " << tuple.destinationPort << std::endl;
            if (tuple.destinationPort == nrPort && tuple.destinationAddress == ueNrAddress)
            {
                nrFlow = BuildFlowSummary("NR", entry.second, simTime);
            }
            else if (tuple.destinationPort == wifiPort && tuple.destinationAddress == ueWifiAddress)
            {
                wifiFlow = BuildFlowSummary("WiFi", entry.second, simTime);
            }
            if (tuple.destinationPort == nrPort)
            {
                nrCandidates.emplace_back(tuple, entry.second);
            }
            if (tuple.destinationPort == wifiPort)
            {
                wifiCandidates.emplace_back(tuple, entry.second);
            }
        }
    }

    if (!nrFlow.valid && !nrCandidates.empty())
    {
        nrFlow = BuildFlowSummary("NR", nrCandidates.front().second, simTime);
        std::cout << "NR flow matched by port only; tuple destination "
                  << nrCandidates.front().first.destinationAddress << std::endl;
    }
    if (!wifiFlow.valid && !wifiCandidates.empty())
    {
        wifiFlow = BuildFlowSummary("WiFi", wifiCandidates.front().second, simTime);
        std::cout << "Wi-Fi flow matched by port only; tuple destination "
                  << wifiCandidates.front().first.destinationAddress << std::endl;
    }

    std::cout << "=== Flow Metrics ===" << std::endl;
    PrintFlowSummary(nrFlow);
    PrintFlowSummary(wifiFlow);

    std::cout << "=== RTT Samples ===" << std::endl;
    const auto& pingStats = statsHelper.GetPingStats();
    if (pingStats.empty())
    {
        std::cout << "No ping samples recorded." << std::endl;
    }
    else
    {
        for (const auto& entry : pingStats)
        {
            double avgMs =
                entry.second.samples > 0
                    ? entry.second.total.GetSeconds() / entry.second.samples * 1000.0
                    : 0.0;
            std::cout << "  " << entry.first << " RTT (ms): avg=" << avgMs
                      << " min=" << entry.second.min.GetSeconds() * 1000.0
                      << " max=" << entry.second.max.GetSeconds() * 1000.0
                      << " samples=" << entry.second.samples << std::endl;
        }
    }

    auto interruptionCount = [&](const std::string& name) {
        const auto& interruptions = statsHelper.GetInterruptionCounts();
        auto it = interruptions.find(name);
        return (it != interruptions.end()) ? it->second : 0u;
    };

    std::cout << "=== Link interruptions ===" << std::endl;
    std::cout << "  NR: " << interruptionCount("NR")
              << "  Wi-Fi: " << interruptionCount("WiFi") << std::endl;

    double switchRate =
        simTime.GetSeconds() > 0 ? statsHelper.GetPathSwitches() / simTime.GetSeconds() : 0.0;
    std::cout << "Path switches: " << statsHelper.GetPathSwitches()
              << " (" << switchRate << " switches/s)" << std::endl;

    Simulator::Destroy();
    return 0;
}
