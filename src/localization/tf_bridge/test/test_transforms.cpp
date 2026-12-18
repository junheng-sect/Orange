#include <gtest/gtest.h>
#include <tf_bridge/transforms.hpp>
using namespace tf_bridge;

TEST(Map, SE3) {
  geometry_msgs::Transform tf;
  tf.translation.x=-.6809399816960429; tf.translation.y=-.9078904515674759;
  const double angle=1.254076043862467*M_PI/180;
  tf.rotation.z=sin(angle/2); tf.rotation.w=cos(angle/2);
  auto t=fromTransform(tf);
  geometry_msgs::Pose p;
  geometry_msgs::Twist v;
  p.position.x=.3; p.position.y=-.8;
  for (double a : {-3.14,-.4,0.,.2,3.14}) {
    p.orientation.z=sin(a/2); p.orientation.w=cos(a/2);
    auto q=apply(t,planar(p,.2));
    auto back=apply(t.inverse(),q);
    EXPECT_NEAR(q.position.x,tf.translation.x+.3*cos(angle)+.8*sin(angle),1e-12);
    EXPECT_NEAR(back.position.y,-.8,1e-12);
    EXPECT_DOUBLE_EQ(q.position.z,.2);
    v.linear.x=-.5; v.angular.z=.2;
    auto w=rotate(q.orientation,v);
    EXPECT_NEAR(w.linear.y,-.5*sin(a+angle),1e-12);
    EXPECT_NEAR(w.angular.z,.2,1e-12);
  }
  p.orientation.x=.5;
  EXPECT_NEAR(apply(t.inverse(),apply(t,p)).orientation.x,.5/sqrt(1.25),1e-12);
  p.position.x=NAN;
  EXPECT_THROW(apply(t,p),std::invalid_argument);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
