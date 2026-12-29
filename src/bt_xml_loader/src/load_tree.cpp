// Parse process_order.xml with BehaviorTree.CPP v4.
// AlwaysFailure is a builtin leaf. ForceFailure is a decorator and is not used.
//
// Retry is a *factory registration* of BT::RetryNode under the XML id "Retry".
// RetryNode (retry_node.cpp) ticks the child while it returns FAILURE, at most
// num_attempts times, and returns SUCCESS if the child succeeds. It is not
// KeepRunningUntilFailure. num_attempts == -1 would be unbounded; the mission
// XML uses 2 and 3.
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/decorators/retry_node.h>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

static int g_stub_enters = 0;

static BT::NodeStatus dummy_success(BT::TreeNode&)
{
  return BT::NodeStatus::SUCCESS;
}

static BT::NodeStatus stub_always_fail(BT::TreeNode&)
{
  g_stub_enters++;
  return BT::NodeStatus::FAILURE;
}

static void register_retry_as_retry_node(BT::BehaviorTreeFactory& factory)
{
  // Name mapping in the factory onto RetryNode. Not a tag substitution.
  factory.registerNodeType<BT::RetryNode>("Retry");
}

static int prove_attempt_count(int n)
{
  BT::BehaviorTreeFactory factory;
  register_retry_as_retry_node(factory);
  factory.registerSimpleAction("Stub", stub_always_fail);
  std::string xml =
      "<root BTCPP_format=\"4\"><BehaviorTree>"
      "<Retry num_attempts=\"" +
      std::to_string(n) + "\"><Stub/></Retry>"
      "</BehaviorTree></root>";
  g_stub_enters = 0;
  auto tree = factory.createTreeFromText(xml);
  BT::NodeStatus st = BT::NodeStatus::RUNNING;
  const int cap = n + 16;
  int ticks = 0;
  while (st == BT::NodeStatus::RUNNING && ticks < cap) {
    st = tree.tickOnce();
    ticks++;
  }
  if (st == BT::NodeStatus::RUNNING) {
    std::cerr << "FAIL Retry(" << n << ") still RUNNING after " << ticks
              << " ticks (unbounded RetryUntilSuccessful / KeepRunningUntilFailure?)\n";
    return 1;
  }
  if (st != BT::NodeStatus::FAILURE) {
    std::cerr << "FAIL Retry(" << n << ") did not return FAILURE\n";
    return 1;
  }
  if (g_stub_enters != n) {
    std::cerr << "FAIL Retry(" << n << ") entered stub " << g_stub_enters
              << " times, expected " << n << "\n";
    return 1;
  }
  std::cout << "PASS Retry(" << n << ") entered stub exactly " << n << " times\n";
  return 0;
}

int main(int argc, char** argv)
{
  if (argc >= 2 && std::string(argv[1]) == "--prove-attempts") {
    if (prove_attempt_count(3) != 0) {
      return 1;
    }
    if (prove_attempt_count(2) != 0) {
      return 1;
    }
    return 0;
  }
  if (argc < 2) {
    std::cerr << "usage: load_tree <process_order.xml>\n"
                 "       load_tree --prove-attempts\n";
    return 2;
  }
  std::ifstream in(argv[1]);
  if (!in) {
    std::cerr << "FAIL cannot open " << argv[1] << "\n";
    return 1;
  }
  std::stringstream buf;
  buf << in.rdbuf();

  BT::BehaviorTreeFactory factory;
  register_retry_as_retry_node(factory);
  const char* actions[] = {
      "NavigateToNamedPose", "LoadPartAtBin", "DockAtStation", "EstimatePose",
      "PickAndPlace",        "LogFault",      "RedockOrRefreshPose",
      "ReportOrderComplete", "AcquireStation", "ReleaseStation"};
  for (const char* id : actions) {
    BT::PortsList ports;
    if (std::string(id) == "NavigateToNamedPose") {
      ports = {BT::InputPort<std::string>("pose_name")};
    }
    factory.registerSimpleAction(id, dummy_success, ports);
  }

  try {
    auto tree = factory.createTreeFromText(buf.str());
    (void)tree;
  } catch (const std::exception& e) {
    std::cerr << "FAIL BT.CPP v4 load: " << e.what() << "\n";
    return 1;
  }
  std::cout << "PASS BT.CPP v4 load: " << argv[1] << "\n";
  std::cout << "AlwaysFailure is a registered v4 leaf.\n";
  std::cout << "Retry is factory-registered as BT::RetryNode (num_attempts).\n";
  return 0;
}
