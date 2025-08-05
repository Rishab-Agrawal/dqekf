#ifndef ARC_DQ_H
#define ARC_DQ_H

typedef double dq_t[8];

void Qrotation(dq_t Qr,double roll, double pitch, double yaw); // yaw (Z), pitch (Y), roll (X)
void dq_cr_translation( dq_t O, const double s[3]);
void dq_cr_initial_vector( dq_t O, const double t[3] );
void dq_cr_conj( dq_t O, const dq_t Q );
void normalize( dq_t Qnorm, const dq_t Q );
void dq_op_add( dq_t O, const dq_t P, const dq_t Q );
void dq_op_sub( dq_t O, const dq_t P, const dq_t Q );
void dq_op_mul( dq_t PQ, const dq_t P, const dq_t Q );
void dq_s_mul(dq_t O, double num);
void point_translation(dq_t O, const double s[3], const double c[3]);
void point_rotation(dq_t O, const double s[3],double roll, double pitch, double yaw );
void transformation(dq_t O, const double s[3],const double d[3],double roll, double pitch, double yaw);

#endif
