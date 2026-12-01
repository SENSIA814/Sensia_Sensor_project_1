// Same six-state, gravity-constrained ESKF equations as n300_imu/eskf.py.
// Fixed-size double precision only; no fast-math or internal worker threads.
#include <Eigen/Dense>
#include <cmath>
#include <limits>
using V3 = Eigen::Vector3d;
using V4 = Eigen::Vector4d;
using M3 = Eigen::Matrix3d;
using M6 = Eigen::Matrix<double,6,6>;
using R6 = Eigen::Matrix<double,6,6,Eigen::RowMajor>;
using M26 = Eigen::Matrix<double,2,6>;
using M62 = Eigen::Matrix<double,6,2>;
static M3 skew(const V3& v) {
    M3 k; k << 0,-v.z(),v.y(),v.z(),0,-v.x(),-v.y(),v.x(),0; return k;
}
static V4 expq(const V3& v) {
    double a=v.norm(),s=a?std::sin(a/2)/a:.5;
    return V4(std::cos(a/2),s*v.x(),s*v.y(),s*v.z());
}
static V4 multiply(const V4& a,const V4& b) {
    return V4(a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],
              a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
              a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],
              a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]);
}
static M3 rotation(V4 q) {
    q.normalize();double w=q[0],x=q[1],y=q[2],z=q[3];M3 r;
    r << 1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),
         2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),
         2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y);return r;
}
static M3 right_jacobian(const V3& v) {
    double a=v.norm();M3 k=skew(v);
    if(a<1e-5)return M3::Identity()-.5*k+k*k/6;
    return M3::Identity()-(1-std::cos(a))/(a*a)*k+(a-std::sin(a))/(a*a*a)*(k*k);
}
extern "C" int n300_eskf_abi() { return 1; }
extern "C" int n300_predict(double* qp,const double* bp,double* pp,const double* gp,
                             double dt,double gyro_noise,double bias_walk) {
    if(!(dt>0 && dt<=.1))return -1;
    Eigen::Map<V4> q(qp);Eigen::Map<const V3> bias(bp),gyro(gp);Eigen::Map<R6> p(pp);
    V3 v=(gyro-bias)*dt;V4 nq=multiply(q,expq(v));nq.normalize();
    M6 f=M6::Identity(),qn=M6::Zero();
    f.topLeftCorner<3,3>()=rotation(expq(-v));
    f.topRightCorner<3,3>()=-right_jacobian(v)*dt;
    double qb=bias_walk*bias_walk;
    qn.topLeftCorner<3,3>()=M3::Identity()*(gyro_noise*gyro_noise*dt+qb*dt*dt*dt/3);
    qn.topRightCorner<3,3>()=-M3::Identity()*qb*dt*dt/2;
    qn.bottomLeftCorner<3,3>()=qn.topRightCorner<3,3>();
    qn.bottomRightCorner<3,3>()=M3::Identity()*qb*dt;
    M6 np=f*p*f.transpose()+qn;np=((np+np.transpose())*.5).eval();
    if(!nq.allFinite() || !np.allFinite())return -2;
    q=nq;p=np;return 0;
}
extern "C" int n300_correct(double* qp,double* bp,double* pp,const double* ap,
                             double gravity,double noise,double* result) {
    for(int i=0;i<10;++i)result[i]=0;
    result[0]=std::numeric_limits<double>::quiet_NaN();
    Eigen::Map<V4> q(qp);Eigen::Map<V3> bias(bp);Eigen::Map<R6> p(pp);Eigen::Map<const V3> acc(ap);
    double norm=acc.norm(),dev=std::abs(norm-gravity);
    if(norm<1e-6 || dev>.15*gravity)return 0;
    V3 h=rotation(q).row(2).transpose(),z=acc/norm,axis=V3::Zero();
    Eigen::Index index;h.cwiseAbs().minCoeff(&index);axis[index]=1;
    V3 t1=h.cross(axis).normalized();Eigen::Matrix<double,2,3> tangent;
    tangent.row(0)=t1.transpose();tangent.row(1)=h.cross(t1).transpose();
    M26 H=M26::Zero();H.leftCols<3>()=tangent*skew(h);
    Eigen::Vector2d residual=tangent*(z-h);
    double ratio=dev/(.035*gravity),variance=noise*noise*(1+ratio*ratio);
    Eigen::Matrix2d R=Eigen::Matrix2d::Identity()*variance,S=H*p*H.transpose()+R;
    if(!S.allFinite() || S.determinant()<=0)return -2;
    Eigen::PartialPivLU<Eigen::Matrix2d> lu(S);
    result[0]=residual.dot(lu.solve(residual));
    if(result[0]>9.21034 || z.dot(h)<.5)return 0;
    M62 K=lu.solve(H*p).transpose();
    K.topRows<3>()-=(h*(h.transpose()*K.topRows<3>())).eval();
    K.bottomRows<3>()-=(h*(h.transpose()*K.bottomRows<3>())).eval();
    Eigen::Matrix<double,6,1> correction=K*residual;
    V4 nq=multiply(q,expq(correction.head<3>()));nq.normalize();V3 nb=bias+correction.tail<3>();
    M6 A=M6::Identity()-K*H,np=A*p*A.transpose()+K*R*K.transpose(),reset=M6::Identity();
    reset.topLeftCorner<3,3>()=right_jacobian(correction.head<3>());
    np=(reset*np*reset.transpose()).eval();np=((np+np.transpose())*.5).eval();
    if(!nq.allFinite() || !nb.allFinite() || !np.allFinite())return -2;
    q=nq;bias=nb;p=np;result[1]=1;
    for(int i=0;i<6;++i)result[i+2]=correction[i];
    result[8]=h.dot(correction.head<3>());result[9]=h.dot(correction.tail<3>());return 0;
}
