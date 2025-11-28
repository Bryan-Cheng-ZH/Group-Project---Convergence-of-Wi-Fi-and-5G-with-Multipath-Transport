/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * MpTcp WiFi + LTE example + total metrics (FlowMonitor, C++98)
 *
 * Topology:
 *   - UE node: simultaneously connected to WiFi (STA) and LTE (UE)
 *   - eNB node: LTE base station
 *   - PGW node: created by the EPC helper
 *   - remoteHost: acts as both the WiFi AP and the EPC backhaul peer (server)
 *
 * MPTCP application flows:
 *   - WiFi flow: UE -> remoteHost WiFi IP (10.1.1.2:9)
 *   - LTE  flow: UE -> remoteHost EPC backhaul IP (1.0.0.2:10)
 *
 * Rule-based mode (mode = mptcp):
 *   The parameter wifiBgRateMbps represents the Wi-Fi background traffic rate
 *   and is used to define congestion severity:
 *
 *     - Light congestion : wifiBgRateMbps <= lowCongThr
 *     - Medium congestion: lowCongThr < wifiBgRateMbps <= highCongThr
 *     - Heavy congestion : wifiBgRateMbps > highCongThr
 *
 *   For each congestion level:
 *
 *   Light congestion:
 *     - Always use Wi-Fi only for the MPTCP connection.
 *
 *   Medium congestion:
 *     - When there is no background Wi-Fi traffic, use Wi-Fi only.
 *     - While the background Wi-Fi traffic is active, enable multipath
 *       (Wi-Fi + LTE). Both subflows are active.
 *     - After the background traffic stops, fall back to Wi-Fi only again.
 *
 *   Heavy congestion:
 *     - Before background Wi-Fi traffic starts, use Wi-Fi only.
 *     - Once background Wi-Fi traffic starts, switch to LTE-only and stop
 *       using the Wi-Fi path for the remainder of the session.
 */

#include <string>
#include <fstream>
#include <map>
#include <vector>

#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/internet-module.h"
#include "ns3/applications-module.h"
#include "ns3/wifi-module.h"
#include "ns3/mobility-module.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/lte-module.h"

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("MpTcpBulkSendWifiLteExample");

// ================== Global variables for stall statistics ==================
// g_monitor: pointer to the FlowMonitor instance used to retrieve per-flow stats
static Ptr<FlowMonitor> g_monitor;
// g_lastTotalRx: total received bytes (summed over all flows) at the previous
// sampling instant (one-second granularity)
static uint64_t         g_lastTotalRx = 0;
// g_stallSeconds: number of seconds for which the total received bytes did not
// increase at all (diffBytes == 0), indicating application-level stalling
static uint32_t         g_stallSeconds = 0;

// This helper function periodically updates stall statistics.
// It is scheduled once per second. For each call, it:
//   1) Retrieves FlowMonitor stats for all flows.
//   2) Sums up all rxBytes over all flows.
//   3) Compares the new total with the previous total (g_lastTotalRx).
//      If no new bytes were received (difference is zero), it counts that
//      second as a stall (increments g_stallSeconds).
//   4) Reschedules itself to run again one second later.
// Note: it does not log or print per-second throughput; it only keeps track of
//       stall duration.
static void
UpdateStallStats ()
{
  if (g_monitor == 0)
    {
      return;
    }

  // Retrieve the statistics for all monitored flows
  std::map<FlowId, FlowMonitor::FlowStats> stats = g_monitor->GetFlowStats ();

  uint64_t totalRx = 0;
  std::map<FlowId, FlowMonitor::FlowStats>::const_iterator it;
  for (it = stats.begin (); it != stats.end (); ++it)
    {
      totalRx += it->second.rxBytes;
    }

  uint64_t diffBytes = totalRx - g_lastTotalRx;
  if (diffBytes == 0)
    {
      // No new data received during this one-second interval: count one stall second
      ++g_stallSeconds;
    }
  g_lastTotalRx = totalRx;

  // Schedule the next sampling event one second later
  Simulator::Schedule (Seconds (1.0), &UpdateStallStats);
}

int
main (int argc, char *argv[])
{
  // ======= Command-line parameters: mode + Wi-Fi congestion configuration =======
  // mode: wifi / lte / mptcp
  std::string mode = "mptcp";
  // WiFi background UDP traffic rate (Mbps), used to emulate congestion
  double wifiBgRateMbps = 25.0;
  // Start time of WiFi background traffic (seconds)
  double wifiBgStart    = 4.0;
  // Stop time of WiFi background traffic (seconds)
  double wifiBgStop     = 8.0;

  // Application stop time and overall simulation stop time
  double appStopTime    = 10.0;
  double simStopTime    = 12.0;

  // Congestion severity thresholds (Mbps)
  double lowCongThr  = 5.0;   // Threshold separating light and medium congestion
  double highCongThr = 20.0;  // Threshold separating medium and heavy congestion

  CommandLine cmd;
  cmd.AddValue ("mode", "wifi | lte | mptcp (rule-based mode)", mode);
  cmd.AddValue ("wifiBgRateMbps", "WiFi background UDP rate (Mbps)", wifiBgRateMbps);
  cmd.AddValue ("wifiBgStart", "WiFi background traffic start time (s)", wifiBgStart);
  cmd.AddValue ("wifiBgStop", "WiFi background traffic stop time (s)", wifiBgStop);
  cmd.AddValue ("lowCongThr",  "Low congestion threshold (Mbps)", lowCongThr);
  cmd.AddValue ("highCongThr", "High congestion threshold (Mbps)", highCongThr);
  cmd.Parse (argc, argv);

  std::cout << "Simulation mode = " << mode
            << ", wifiBgRateMbps = " << wifiBgRateMbps
            << ", wifiBgStart = " << wifiBgStart
            << ", wifiBgStop = " << wifiBgStop
            << ", lowCongThr = " << lowCongThr
            << ", highCongThr = " << highCongThr
            << std::endl;

  // Enable MPTCP logs (requires NS_LOG environment variable to be set
  // appropriately when running the simulation)
  LogComponentEnable ("MpTcpSocketBase", LOG_INFO);
  LogComponentEnable ("MpTcpBulkSendWifiLteExample", LOG_INFO);

  // ============= MPTCP configuration (same as your original settings) =============
  // Enable ECMP routing for Ipv4 global routing, allowing multiple equal-cost paths
  Config::SetDefault ("ns3::Ipv4GlobalRouting::FlowEcmpRouting", BooleanValue (true));
  // Set default TCP segment size
  Config::SetDefault ("ns3::TcpSocket::SegmentSize", UintegerValue (1400));
  // Disable delayed ACK aggregation (send ACKs immediately)
  Config::SetDefault ("ns3::TcpSocket::DelAckCount", UintegerValue (0));
  // Configure DropTail queue to operate in "packet count" mode, not bytes
  Config::SetDefault ("ns3::DropTailQueue::Mode", StringValue ("QUEUE_MODE_PACKETS"));
  // Maximum number of packets in the DropTail queue
  Config::SetDefault ("ns3::DropTailQueue::MaxPackets", UintegerValue (100));

  // Use MpTcpSocketBase as the TCP implementation for all TCP sockets
  Config::SetDefault ("ns3::TcpL4Protocol::SocketType",
                      TypeIdValue (MpTcpSocketBase::GetTypeId ()));
  // Allow at most 8 MPTCP subflows (paths) per connection
  Config::SetDefault ("ns3::MpTcpSocketBase::MaxSubflows", UintegerValue (8));

  // ===================== LTE + EPC topology =====================
  // UE node (client)
  NodeContainer ueNodes;
  ueNodes.Create (1);

  // eNB node (LTE base station)
  NodeContainer enbNodes;
  enbNodes.Create (1);

  // EPC + PGW: create LTE helper and EPC helper; PGW is returned by EPC helper
  Ptr<LteHelper> lteHelper = CreateObject<LteHelper> ();
  Ptr<PointToPointEpcHelper> epcHelper = CreateObject<PointToPointEpcHelper> ();
  lteHelper->SetEpcHelper (epcHelper);

  Ptr<Node> pgw = epcHelper->GetPgwNode ();

  // remoteHost node (server), which also acts as the WiFi AP
  NodeContainer remoteHostContainer;
  remoteHostContainer.Create (1);
  Ptr<Node> remoteHost = remoteHostContainer.Get (0);

  // ===================== Install MobilityModel first (very important) =====================
  MobilityHelper mobility;
  mobility.SetMobilityModel ("ns3::ConstantPositionMobilityModel");

  // Install a constant position mobility model to UE / eNB / remoteHost / PGW
  mobility.Install (ueNodes);
  mobility.Install (enbNodes);
  mobility.Install (remoteHostContainer);

  NodeContainer pgwContainer;
  pgwContainer.Add (pgw);
  mobility.Install (pgwContainer);

  // ===================== Internet protocol stack =====================
  InternetStackHelper internet;
  internet.Install (ueNodes);
  internet.Install (remoteHostContainer);
  // The protocol stack for PGW is installed by the EPC helper; do NOT install it again.

  // ===================== PGW <-> remoteHost backhaul link (point-to-point) =====================
  PointToPointHelper p2ph;
  p2ph.SetDeviceAttribute ("DataRate", StringValue ("1Gbps"));
  p2ph.SetChannelAttribute ("Delay", StringValue ("10ms"));
  NetDeviceContainer internetDevices = p2ph.Install (pgw, remoteHost);

  Ipv4AddressHelper ipv4h;
  ipv4h.SetBase ("1.0.0.0", "255.0.0.0");
  Ipv4InterfaceContainer internetIpIfaces = ipv4h.Assign (internetDevices);
  // Index 0: PGW, index 1: remoteHost
  Ipv4Address remoteHostEpcAddr = internetIpIfaces.GetAddress (1);

  // ===================== LTE device installation (after MobilityModel is set) =====================
  NetDeviceContainer enbDevs = lteHelper->InstallEnbDevice (enbNodes);
  NetDeviceContainer ueDevs  = lteHelper->InstallUeDevice (ueNodes);

  // Assign LTE IP addresses to the UE (default LTE network is 7.0.0.0/8)
  Ipv4InterfaceContainer ueIpIface =
    epcHelper->AssignUeIpv4Address (NetDeviceContainer (ueDevs));
  // ueIpIface.GetAddress(0) gives the UE's LTE IP address

  // Attach UE to the eNB (configure radio link)
  lteHelper->Attach (ueDevs.Get (0), enbDevs.Get (0));

  // Static routing configuration (following the lena-simple-epc example)
  Ipv4StaticRoutingHelper ipv4RoutingHelper;

  // Configure a default route at the UE: its default gateway is the EPC's
  // gateway address assigned to the UE
  Ptr<Ipv4StaticRouting> ueStaticRouting =
    ipv4RoutingHelper.GetStaticRouting (ueNodes.Get (0)->GetObject<Ipv4> ());
  ueStaticRouting->SetDefaultRoute (epcHelper->GetUeDefaultGatewayAddress (), 1);

  // At remoteHost, add a route to the UE LTE network (7.0.0.0/8) via the
  // interface connected towards the PGW (interface index 1)
  Ptr<Ipv4StaticRouting> remoteHostStaticRouting =
    ipv4RoutingHelper.GetStaticRouting (remoteHost->GetObject<Ipv4> ());
  remoteHostStaticRouting->AddNetworkRouteTo (Ipv4Address ("7.0.0.0"),
                                              Ipv4Mask ("255.0.0.0"),
                                              1);

  // ===================== WiFi configuration (UE <-> remoteHost) =====================
  // Physical layer + channel
  YansWifiChannelHelper wifiChannel = YansWifiChannelHelper::Default ();
  YansWifiPhyHelper     wifiPhy     = YansWifiPhyHelper::Default ();
  wifiPhy.SetChannel (wifiChannel.Create ());
  // Fixed transmit power (in dBm) for WiFi PHY
  wifiPhy.Set ("TxPowerStart", DoubleValue (20.0));
  wifiPhy.Set ("TxPowerEnd",   DoubleValue (20.0));

  WifiHelper wifi;
  wifi.SetStandard (WIFI_PHY_STANDARD_80211a);
  wifi.SetRemoteStationManager ("ns3::ConstantRateWifiManager",
                                "DataMode",    StringValue ("OfdmRate54Mbps"),
                                "ControlMode", StringValue ("OfdmRate24Mbps"));

  Ssid ssid = Ssid ("mptcp-wifi-ssid");

  // WiFi STA is installed on the UE node
  NodeContainer staNode;
  staNode.Add (ueNodes.Get (0));

  // WiFi AP is installed on the remoteHost node
  NodeContainer apNode;
  apNode.Add (remoteHost);

  NqosWifiMacHelper wifiMac = NqosWifiMacHelper::Default ();

  // Configure STA-side WiFi MAC
  wifiMac.SetType ("ns3::StaWifiMac",
                   "Ssid", SsidValue (ssid),
                   "ActiveProbing", BooleanValue (false));
  NetDeviceContainer staDevice = wifi.Install (wifiPhy, wifiMac, staNode);

  // Configure AP-side WiFi MAC
  wifiMac.SetType ("ns3::ApWifiMac",
                   "Ssid", SsidValue (ssid));
  NetDeviceContainer apDevice = wifi.Install (wifiPhy, wifiMac, apNode);

  NetDeviceContainer wifiDevices;
  wifiDevices.Add (staDevice);
  wifiDevices.Add (apDevice);

  // WiFi network subnet: 10.1.1.0/24
  Ipv4AddressHelper ipv4Wifi;
  ipv4Wifi.SetBase ("10.1.1.0", "255.255.255.0");
  Ipv4InterfaceContainer wifiInterfaces = ipv4Wifi.Assign (wifiDevices);
  // Index 0: UE WiFi IP, index 1: remoteHost WiFi IP
  Ipv4Address ueWifiAddr     = wifiInterfaces.GetAddress (0);
  Ipv4Address remoteWifiAddr = wifiInterfaces.GetAddress (1);

  // ===================== WiFi background traffic: emulate Wi-Fi congestion =====================
  // A UDP OnOff flow from remoteHost to UE is used to create background load
  // over the WiFi path. It sends only between wifiBgStart and wifiBgStop.
  if (wifiBgRateMbps > 0.0)
    {
      uint16_t bgPort = 5000;

      // Receiver: a UDP server application running on the UE
      UdpServerHelper bgServer (bgPort);
      ApplicationContainer bgServerApps = bgServer.Install (ueNodes.Get (0));
      bgServerApps.Start (Seconds (0.0));
      bgServerApps.Stop (Seconds (appStopTime));

      // Sender: OnOff application on remoteHost, sending via WiFi to the UE
      OnOffHelper bgOnOff ("ns3::UdpSocketFactory",
                           Address (InetSocketAddress (ueWifiAddr, bgPort)));
      bgOnOff.SetAttribute ("PacketSize", UintegerValue (1200));
      bgOnOff.SetAttribute ("OnTime",
                            StringValue ("ns3::ConstantRandomVariable[Constant=1]"));
      bgOnOff.SetAttribute ("OffTime",
                            StringValue ("ns3::ConstantRandomVariable[Constant=0]"));

      // Convert Mbps to bps for DataRate configuration
      uint64_t bgRateBps = (uint64_t)(wifiBgRateMbps * 1e6);
      bgOnOff.SetAttribute ("DataRate", DataRateValue (DataRate (bgRateBps)));

      ApplicationContainer bgOnOffApps = bgOnOff.Install (remoteHost);
      bgOnOffApps.Start (Seconds (wifiBgStart));
      bgOnOffApps.Stop (Seconds (wifiBgStop));

      std::cout << "WiFi background traffic enabled: "
                << wifiBgRateMbps << " Mbps, from t="
                << wifiBgStart << "s to " << wifiBgStop << "s" << std::endl;
    }

  // ===================== Application layer: MpTcp Sinks + BulkSend (WiFi + LTE) =====================
  uint16_t wifiPort = 9;
  uint16_t ltePort  = 10;

  // —— WiFi subflow: MPTCP data from UE to remoteHost WiFi IP ——
  MpTcpPacketSinkHelper wifiSinkHelper ("ns3::TcpSocketFactory",
                                        InetSocketAddress (Ipv4Address::GetAny (), wifiPort));
  ApplicationContainer wifiSinkApps = wifiSinkHelper.Install (remoteHost);
  wifiSinkApps.Start (Seconds (0.0));
  wifiSinkApps.Stop (Seconds (appStopTime));

  MpTcpBulkSendHelper wifiSource ("ns3::TcpSocketFactory",
                                  InetSocketAddress (remoteWifiAddr, wifiPort));
  // MaxBytes = 0 means "send infinite data" during the active period
  wifiSource.SetAttribute ("MaxBytes", UintegerValue (0));
  ApplicationContainer wifiSourceApps = wifiSource.Install (ueNodes.Get (0));

  // —— LTE subflow: MPTCP data from UE to remoteHost EPC backhaul IP ——
  MpTcpPacketSinkHelper lteSinkHelper ("ns3::TcpSocketFactory",
                                       InetSocketAddress (Ipv4Address::GetAny (), ltePort));
  ApplicationContainer lteSinkApps = lteSinkHelper.Install (remoteHost);
  lteSinkApps.Start (Seconds (0.0));
  lteSinkApps.Stop (Seconds (appStopTime));

  MpTcpBulkSendHelper lteSource ("ns3::TcpSocketFactory",
                                 InetSocketAddress (remoteHostEpcAddr, ltePort));
  // MaxBytes = 0 means "send infinite data" during the active period
  lteSource.SetAttribute ("MaxBytes", UintegerValue (0));
  ApplicationContainer lteSourceApps = lteSource.Install (ueNodes.Get (0));

  // ======== Vectors for recording path switching events (for CSV output) ========
  std::vector<double>      pathSwitchTimes;
  std::vector<std::string> pathSwitchDesc;

  // ======== Implement "access selection / multipath rules" based on mode + congestion level ========
  if (mode == "wifi")
    {
      // Use Wi-Fi only (single-path) for the entire session
      wifiSourceApps.Start (Seconds (0.5));
      wifiSourceApps.Stop (Seconds (appStopTime));

      std::cout << "[RULE] mode=wifi: only Wi-Fi path is used during [0.5s, "
                << appStopTime << "s]." << std::endl;
    }
  else if (mode == "lte")
    {
      // Use LTE only (single-path) for the entire session
      lteSourceApps.Start (Seconds (0.5));
      lteSourceApps.Stop (Seconds (appStopTime));

      std::cout << "[RULE] mode=lte: only LTE path is used during [0.5s, "
                << appStopTime << "s]." << std::endl;
    }
  else // mode == "mptcp": rule-based mode, with light / medium / heavy congestion cases
    {
      if (wifiBgRateMbps <= lowCongThr)
        {
          // Light congestion: always use Wi-Fi only
          wifiSourceApps.Start (Seconds (0.5));
          wifiSourceApps.Stop (Seconds (appStopTime));

          std::cout << "[RULE] mode=mptcp, LOW congestion: "
                    << "wifiBgRateMbps <= " << lowCongThr
                    << " Mbps, use Wi-Fi ONLY for entire session."
                    << std::endl;
        }
      else if (wifiBgRateMbps <= highCongThr)
        {
          // Medium congestion:
          //   - Before background traffic: Wi-Fi only.
          //   - During background traffic: Wi-Fi + LTE (multipath).
          //   - After background traffic: back to Wi-Fi only.
          wifiSourceApps.Start (Seconds (0.5));
          wifiSourceApps.Stop (Seconds (appStopTime));

          lteSourceApps.Start (Seconds (wifiBgStart));
          lteSourceApps.Stop (Seconds (wifiBgStop));

          // Record path switching events: WiFi -> WiFi+LTE, then WiFi+LTE -> WiFi
          pathSwitchTimes.push_back (wifiBgStart);
          pathSwitchDesc.push_back ("WiFi -> WiFi+LTE");
          pathSwitchTimes.push_back (wifiBgStop);
          pathSwitchDesc.push_back ("WiFi+LTE -> WiFi");

          std::cout << "[RULE] mode=mptcp, MEDIUM congestion: "
                    << lowCongThr << " < wifiBgRateMbps <= " << highCongThr
                    << " Mbps.\n"
                    << "       0.5s~" << wifiBgStart
                    << "s: Wi-Fi only; "
                    << wifiBgStart << "s~" << wifiBgStop
                    << "s: Wi-Fi + LTE (multipath); "
                    << wifiBgStop << "s~" << appStopTime
                    << "s: back to Wi-Fi only."
                    << std::endl;
        }
      else
        {
          // Heavy congestion:
          //   - Before background traffic: Wi-Fi only.
          //   - From the start of background traffic: switch to LTE-only.
          wifiSourceApps.Start (Seconds (0.5));
          wifiSourceApps.Stop (Seconds (wifiBgStart));

          lteSourceApps.Start (Seconds (wifiBgStart));
          lteSourceApps.Stop (Seconds (appStopTime));

          // Record path switching event: WiFi -> LTE
          pathSwitchTimes.push_back (wifiBgStart);
          pathSwitchDesc.push_back ("WiFi -> LTE");

          std::cout << "[RULE] mode=mptcp, HIGH congestion: "
                    << "wifiBgRateMbps > " << highCongThr
                    << " Mbps.\n"
                    << "       0.5s~" << wifiBgStart
                    << "s: Wi-Fi only; from " << wifiBgStart
                    << "s to " << appStopTime
                    << "s: LTE only (switch away from Wi-Fi)."
                    << std::endl;
        }
    }

  // ===================== FlowMonitor installation & stall statistics =====================
  FlowMonitorHelper flowmon;
  g_monitor = flowmon.InstallAll ();

  // Start periodic stall statistics updates at t = 1 s
  // (one-second interval, no per-second throughput printouts)
  Simulator::Schedule (Seconds (1.0), &UpdateStallStats);

  // ===================== Run simulation =====================
  NS_LOG_INFO ("Run Simulation (WiFi + LTE with real LTE module).");
  // Stop the simulator slightly after the application finishes
  Simulator::Stop (Seconds (simStopTime));
  Simulator::Run ();

  // After simulation ends, use FlowMonitor to compute "total throughput"
  std::map<FlowId, FlowMonitor::FlowStats> stats = g_monitor->GetFlowStats ();
  Ptr<Ipv4FlowClassifier> classifier =
    DynamicCast<Ipv4FlowClassifier> (flowmon.GetClassifier ());

  std::cout << "=== Flow stats summary ===" << std::endl;

  // Global aggregated throughput metrics
  uint64_t totalRxBytes = 0;
  double   globalFirstTx = 1e20;
  double   globalLastRx  = 0.0;

  // ======== Additional global packet-loss & jitter accumulation variables ========
  uint64_t totalTxPackets     = 0;
  uint64_t totalRxPackets     = 0;
  uint64_t totalLostPackets   = 0;
  double   sumJitterSeconds   = 0.0;
  uint64_t jitterSampleCount  = 0;

  std::map<FlowId, FlowMonitor::FlowStats>::const_iterator it2;
  for (it2 = stats.begin (); it2 != stats.end (); ++it2)
    {
      FlowId flowId = it2->first;
      FlowMonitor::FlowStats const &st = it2->second;

      Ipv4FlowClassifier::FiveTuple t = classifier->FindFlow (flowId);
      std::cout << "Flow " << flowId << " (" << t.sourceAddress << " -> "
                << t.destinationAddress << ")\n";
      std::cout << "  TxBytes: " << st.txBytes
                << "  RxBytes: " << st.rxBytes;

      if (st.timeLastRxPacket > st.timeFirstTxPacket)
        {
          // Average per-flow throughput [Mbps] based on FlowMonitor timestamps
          double avgThr = st.rxBytes * 8.0 /
                          (st.timeLastRxPacket.GetSeconds () -
                           st.timeFirstTxPacket.GetSeconds ()) / 1e6;
          std::cout << "  Throughput(avg): " << avgThr << " Mbps\n";
        }
      else
        {
          std::cout << "  Throughput(avg): 0 Mbps\n";
        }

      totalRxBytes += st.rxBytes;

      // Update global firstTx / lastRx only for flows that transmitted
      // and received at least some data
      if (st.txBytes > 0 && st.rxBytes > 0)
        {
          double firstTx = st.timeFirstTxPacket.GetSeconds ();
          double lastRx  = st.timeLastRxPacket.GetSeconds ();

          if (firstTx < globalFirstTx)
            {
              globalFirstTx = firstTx;
            }
          if (lastRx > globalLastRx)
            {
              globalLastRx = lastRx;
            }
        }

      // ======== Accumulate Tx/Rx/loss & jitter for global statistics ========
      totalTxPackets   += st.txPackets;
      totalRxPackets   += st.rxPackets;
      totalLostPackets += st.lostPackets;

      // In FlowMonitor, jitterSum is the total sum of inter-arrival jitter
      // (represented as a time value). For a flow with N received packets,
      // the number of jitter samples is (N - 1).
      if (st.rxPackets > 1)
        {
          sumJitterSeconds  += st.jitterSum.GetSeconds ();
          jitterSampleCount += (st.rxPackets - 1);
        }
    }

  double duration = 0.0;
  double totalThroughputMbps = 0.0;
  if (globalLastRx > globalFirstTx)
    {
      duration = globalLastRx - globalFirstTx; // seconds
      totalThroughputMbps =
        totalRxBytes * 8.0 / duration / 1e6;   // bits/s -> Mbps

      std::cout << "=== Global total throughput ===" << std::endl;
      std::cout << "  TotalRxBytes: " << totalRxBytes << " bytes" << std::endl;
      std::cout << "  Duration: " << duration << " s" << std::endl;
      std::cout << "  Total throughput: " << totalThroughputMbps << " Mbps" << std::endl;
    }
  else
    {
      std::cout << "=== Global total throughput ===" << std::endl;
      std::cout << "  Duration <= 0, cannot compute throughput." << std::endl;
    }

  // ======== Compute global packet loss rate & average jitter ========
  double packetLossRate = 0.0;   // range [0, 1]
  if (totalTxPackets > 0)
    {
      packetLossRate = static_cast<double> (totalLostPackets) /
                       static_cast<double> (totalTxPackets);
    }

  double avgJitterSeconds = 0.0;
  double avgJitterMs      = 0.0;
  if (jitterSampleCount > 0)
    {
      avgJitterSeconds = sumJitterSeconds / static_cast<double> (jitterSampleCount);
      avgJitterMs      = avgJitterSeconds * 1000.0;
    }

  std::cout << "=== Packet loss & jitter (global) ===" << std::endl;
  std::cout << "  TotalTxPackets: "   << totalTxPackets   << std::endl;
  std::cout << "  TotalRxPackets: "   << totalRxPackets   << std::endl;
  std::cout << "  TotalLostPackets: " << totalLostPackets << std::endl;
  std::cout << "  PacketLossRate: "   << packetLossRate   << std::endl;
  std::cout << "  AvgJitter: "        << avgJitterSeconds << " s ("
            << avgJitterMs << " ms)" << std::endl;

  std::cout << "=== Stall statistics ===" << std::endl;
  std::cout << "  Stall seconds (no new bytes in that second): "
            << g_stallSeconds << std::endl;

  // ===================== Write 5 CSV files with summary metrics =====================

  // 1) Overall throughput CSV: total_throughput.csv
  {
    std::ofstream thrFile ("total_throughput.csv");
    if (thrFile.is_open ())
      {
        thrFile << "mode,wifiBgRateMbps,lowCongThr,highCongThr,"
                << "totalRxBytes,duration_s,totalThroughput_Mbps\n";
        thrFile << mode << ","
                << wifiBgRateMbps << ","
                << lowCongThr << ","
                << highCongThr << ","
                << totalRxBytes << ","
                << duration << ","
                << totalThroughputMbps << "\n";
        thrFile.close ();
      }
  }

  // 2) Path switching times CSV: path_switch.csv
  //    Each record describes a logical switching event between path sets
  {
    std::ofstream psFile ("path_switch.csv");
    if (psFile.is_open ())
      {
        psFile << "index,time_s,description\n";
        std::size_t i;
        for (i = 0; i < pathSwitchTimes.size (); ++i)
          {
            psFile << i << ","
                   << pathSwitchTimes[i] << ","
                   << pathSwitchDesc[i] << "\n";
          }
        psFile.close ();
      }
  }

  // 3) Stall time CSV: stall_stats.csv
  //    Contains the total number of stall seconds for the entire run
  {
    std::ofstream stallFile ("stall_stats.csv");
    if (stallFile.is_open ())
      {
        stallFile << "mode,wifiBgRateMbps,total_stall_seconds\n";
        stallFile << mode << ","
                  << wifiBgRateMbps << ","
                  << g_stallSeconds << "\n";
        stallFile.close ();
      }
  }

  // 4) Packet loss CSV: packet_loss.csv
  //    Global packet-level statistics including loss rate
  {
    std::ofstream lossFile ("packet_loss.csv");
    if (lossFile.is_open ())
      {
        lossFile << "mode,wifiBgRateMbps,lowCongThr,highCongThr,"
                 << "totalTxPackets,totalRxPackets,totalLostPackets,packetLossRate\n";
        lossFile << mode << ","
                 << wifiBgRateMbps << ","
                 << lowCongThr << ","
                 << highCongThr << ","
                 << totalTxPackets << ","
                 << totalRxPackets << ","
                 << totalLostPackets << ","
                 << packetLossRate << "\n";
        lossFile.close ();
      }
  }

  // 5) Jitter CSV: jitter_stats.csv
  //    Average jitter (both in seconds and milliseconds) over all flows
  {
    std::ofstream jitterFile ("jitter_stats.csv");
    if (jitterFile.is_open ())
      {
        jitterFile << "mode,wifiBgRateMbps,lowCongThr,highCongThr,"
                   << "avgJitter_s,avgJitter_ms\n";
        jitterFile << mode << ","
                   << wifiBgRateMbps << ","
                   << lowCongThr << ","
                   << highCongThr << ","
                   << avgJitterSeconds << ","
                   << avgJitterMs << "\n";
        jitterFile.close ();
      }
  }

  Simulator::Destroy ();
  NS_LOG_INFO ("Done.");
  return 0;
}
