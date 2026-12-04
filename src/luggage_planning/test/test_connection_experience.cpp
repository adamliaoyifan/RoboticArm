#include "luggage_planning/connection_experience.hpp"
#include <cassert>
#include <iostream>
#include <stdexcept>

using namespace luggage_planning;
template<class F> void refused(F f) {
  bool caught=false;
  try { f(); } catch (const std::invalid_argument&) { caught=true; }
  assert(caught);
}

int main() {
  ConnectionExperienceSession session;
  const JointRows path={{0,0,0,0,0,0},{.1,.2,.3,.4,.5,6.2},{.2,.3,.4,.5,.6,6.3}};
  refused([&]{ session.open("",1,4096,100); });
  refused([&]{ session.close("",0); });
  session.open("request-one",1,4096,100);
  session.open("request-one",1,4096,100);
  refused([&]{ session.open("foreign",2,4096,100); });
  refused([&]{ session.open("request-one",1,4096,101); });
  refused([&]{ session.open("request-one",1,8192,100); });
  assert(session.retain("frozen-scene-A",path,"rpc-one"));
  assert(session.path_count()==1 && session.find("frozen-scene-A"));
  assert(!session.find("changed-scene-B"));
  const auto bytes=session.bytes();
  assert(session.retain("frozen-scene-A",path,"rpc-repeat"));
  assert(session.path_count()==1 && session.bytes()==bytes);
  auto winding=path;
  winding[1][5]-=6.283185307179586;
  assert(session.retain("frozen-scene-A",winding,"rpc-other-winding"));
  assert(session.path_count()==2);
  auto nearby=path;
  nearby[1][0]+=.001; // Distinct path despite close contact joints.
  assert(session.retain("frozen-scene-A",nearby,"rpc-other-path"));
  assert(session.path_count()==3);
  assert(!session.retain("new-scene",path,"resource-control"));
  assert(session.exhausted() && session.bytes()<=4096);
  assert(session.find("frozen-scene-A")->paths.size()==3);
  refused([&]{ session.close("foreign",1); });
  session.close("request-one",1);
  assert(!session.active() && !session.bytes() && !session.find("frozen-scene-A"));
  session.close("request-one",1);
  refused([&]{ session.open("request-one",1,4096,100); });
  // A cancellation can overtake the first query: closing an unseen newer
  // generation must also prevent its delayed SOLVE from opening it.
  session.close("cancelled-before-delivery",2);
  refused([&]{ session.open("cancelled-before-delivery",2,4096,100); });
  session.open("request-three",3,4096,100);
  assert(!session.find("frozen-scene-A"));
  assert(session.retain("frozen-scene-A",path,"rpc-three"));
  session.clear_graph();
  assert(!session.path_count() && !session.find("frozen-scene-A") && session.active());
  session.close("request-three",3);
  session.open("request-four",4,16384,100);
  assert(session.retain("stable",path,"prior-valid-rpc"));
  const auto before_rollback=session.bytes();
  unsigned clock_reads=0;
  assert(!session.retain("stable",nearby,"late-unpublished-rpc",[&]{return ++clock_reads==3;}));
  assert(session.path_count()==1 && session.find("stable")->paths.size()==1);
  assert(session.find("stable")->paths[0].rows==path);
  assert(session.find("stable")->paths[0].source=="prior-valid-rpc");
  assert(session.bytes()>=before_rollback && session.bytes()<=16384);
  const auto after_rollback=session.bytes();
  assert(!session.retain("never-committed",path,"cancelled-rpc",[]{return true;}));
  assert(!session.find("never-committed") && session.bytes()==after_rollback);
  session.close("request-four",4);
  std::cout << "{\"passed\":true,\"scope\":\"session ownership, exact paths, resource admission and terminal cleanup\"}\n";
}
