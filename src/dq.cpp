#include "mp_sem3/dq.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

void Qrotation(dq_t Qr,double roll, double pitch, double yaw) // yaw (Z), pitch (Y), roll (X)
{
   double cy = cos(yaw *3.1416* 0.5/180);
   double sy = sin(yaw *3.1416* 0.5/180);
   double cp = cos(pitch *3.1416* 0.5/180);
   double sp = sin(pitch *3.1416* 0.5/180);
   double cr = cos(roll *3.1416* 0.5/180);
   double sr = sin(roll *3.1416* 0.5/180);

   Qr[0]= cr * cp * cy + sr * sp * sy;//qw
   Qr[1]= sr * cp * cy - cr * sp * sy;//qx
   Qr[2]= cr * sp * cy + sr * cp * sy;//qy
   Qr[3]= cr * cp * sy - sr * sp * cy;//qz
   Qr[4] = 0.;
   Qr[5] = 0.;
   Qr[6] = 0.;
   Qr[7] = 0.;
}

void dq_cr_translation( dq_t O, const double s[3] )
{
   O[0] = 1.;
   O[1] = 0.;
   O[2] = 0.;
   O[3] = 0.;
   O[4] = s[0] / 2.;
   O[5] = s[1] / 2.;
   O[6] = s[2] / 2.;
   O[7] = 0.;
}


void dq_cr_initial_vector( dq_t O, const double t[3] )
{
   O[0] = 1.;
   O[1] = 0.;
   O[2] = 0.;
   O[3] = 0.;
   O[4] = t[0] ;
   O[5] = t[1] ;
   O[6] = t[2] ;
   O[7] = 0.;
}

void dq_cr_conj( dq_t O, const dq_t Q )
{
   O[0] =  Q[0];
   O[1] = -Q[1];
   O[2] = -Q[2];
   O[3] = -Q[3];
   O[4] = Q[4];
   O[5] = Q[5];
   O[6] = Q[6];
   O[7] =  -Q[7];
}


void normalize( dq_t Qnorm, const dq_t Q )
{
	double mag;int h;
	dq_t Qconj;
	dq_cr_conj(Qconj,Q);
	
   mag = Q[0]*Qconj[0] + Q[1]*Qconj[1] + Q[2]*Qconj[2] + Q[3]*Qconj[3]+Q[4]*Qconj[4] + Q[5]*Qconj[5] + Q[6]*Qconj[6] + Q[7]*Qconj[7];
	
   for(h = 0; h < 8; h++)
	{
      Qnorm[h] = Q[h]/mag;
   }
}


void dq_op_add( dq_t O, const dq_t P, const dq_t Q )
{
   int i;
   for (i=0; i<8; i++)
      O[i] = P[i] + Q[i];
}


void dq_op_sub( dq_t O, const dq_t P, const dq_t Q )
{
   int i;
   for (i=0; i<8; i++)
      O[i] = P[i] - Q[i];
}


void dq_op_mul( dq_t PQ, const dq_t P, const dq_t Q )
{
   dq_t T;
   /* Multiplication table:
    *
    *  Q1*Q2 | Q2.1  Q2.i  Q2.j  Q2.k  Q2.ei  Q2.ej  Q2.ek  Q2.e
    *  ------+---------------------------------------------------
    *  Q1.1  |   1     i     j     k    ei     ej     ek      e
    *  Q1.i  |   i    -1     k    -j    -e     ek     -ej    ei
    *  Q1.j  |   j    -k    -1     i    -ek    -e     ei     ej
    *  Q1.k  |   k     j    -i    -1    ej     -ei    -e     ek
    *  Q1.ei |  ei    -e    ek    -ej    0      0      0      0
    *  Q1.ej |  ej    -ek   -e    ei     0      0      0      0
    *  Q1.ek |  ek    ej    -ei   -e     0      0      0      0
    *  Q1.e  |   e    ei     ej   ek     0      0      0      0
    *
    *  We can also decomopose the problem into quaternion multiplication:
    *
    *  Q = q + \epsilon q0
    *  P = p + \epsilon p0
    *  Q*P = q*p + \epsilon(q*p0 + q0*p)
    *
    *  We can treat quaternion multiplication as:
    *
    *  q1 = (r1, v1)
    *  q2 = (r2, v2)
    *  q1*q2 = (r1*r2-v1.v2, r1*v2 + r2*v1 + v1 x v2)
    */
   /* Real quaternion. */
   T[0] = P[0]*Q[0] - P[1]*Q[1] - P[2]*Q[2] - P[3]*Q[3];
   T[1] = P[0]*Q[1] + P[1]*Q[0] + P[2]*Q[3] - P[3]*Q[2];
   T[2] = P[0]*Q[2] + P[2]*Q[0] - P[1]*Q[3] + P[3]*Q[1];
   T[3] = P[0]*Q[3] + P[3]*Q[0] + P[1]*Q[2] - P[2]*Q[1];

   /* Dual unit Quaternion. */
   T[4] = P[4]*Q[0] + P[0]*Q[4] + P[7]*Q[1] + P[1]*Q[7] -
          P[6]*Q[2] + P[2]*Q[6] + P[5]*Q[3] - P[3]*Q[5];
   T[5] = P[5]*Q[0] + P[0]*Q[5] + P[6]*Q[1] - P[1]*Q[6] +
          P[7]*Q[2] + P[2]*Q[7] - P[4]*Q[3] + P[3]*Q[4];
   T[6] = P[6]*Q[0] + P[0]*Q[6] - P[5]*Q[1] + P[1]*Q[5] +
          P[4]*Q[2] - P[2]*Q[4] + P[7]*Q[3] + P[3]*Q[7];
   T[7] = P[7]*Q[0] + P[0]*Q[7] - P[1]*Q[4] - P[4]*Q[1] -
          P[2]*Q[5] - P[5]*Q[2] - P[3]*Q[6] - P[6]*Q[3];

   /* Copy over results. */
   memcpy( PQ, T, sizeof(dq_t) );
}

// void dq_print( const dq_t Q )
// {
//    printf( "(%.3f %.3fi %.3fj %.3fk) + (%.3fie  %.3fje  %.3fke  %.3fe)\n",
//          Q[0], Q[1], Q[2], Q[3], Q[4], Q[5], Q[6], Q[7] );
// }

void point_translation(dq_t O, const double s[3], const double c[3])
{
   dq_t P1,Q,Qconj,Temp;
   dq_cr_initial_vector(P1,s);
   dq_cr_translation(Q,c);
   dq_cr_conj(Qconj,Q);
   dq_op_mul(Temp,Q,P1);
   dq_op_mul(O,Temp,Qconj);
}

void point_rotation(dq_t O, const double s[3],double roll, double pitch, double yaw )
{
   dq_t P1,Q,Qconj,Temp;
   dq_cr_initial_vector(P1,s);
   Qrotation(Q,roll,pitch,yaw);
   dq_cr_conj(Qconj,Q);
   dq_op_mul(Temp,Q,P1);
   dq_op_mul(O,Temp,Qconj);
}

void transformation(dq_t O, const double s[3],const double d[3],double roll, double pitch, double yaw)
{
   dq_t P1,Qin,Temp,Qconj,Q,inter;
   dq_cr_initial_vector(P1,s);
   Qrotation(Qin,roll,pitch,yaw);
   dq_cr_translation(Temp,d);
   dq_op_mul(Q,Qin,Temp);
   dq_cr_conj(Qconj,Q);
   dq_op_mul(inter,Q,P1);
   dq_op_mul(O,inter,Qconj);
}

void dq_s_mul(dq_t O, double num){
   for(int i = 0; i<8; i++){
      O[i] = num*O[i];
   }
}

// int main()
// {
//    int i,x;dq_t P,Q,O; double s[3],c[3],d[3];
//    while(1){
//    printf("1.Dual Quaternion Arithematic\n 2.Only Translation\n 3.Only rotation\n 4.Complete Transformation(Translation+Rotation)\n Select from the above choices:\n");
//    scanf("%d",&i);
//    switch(i)
//    {
//    case 1:
//       {printf("enter first dual quaternion\n");
//       for(x=0;x<8;x++)
//          {scanf("%lf",&P[x]);}
//       printf("enter second dual quaternion\n");
//       for(x=0;x<8;x++)
//          {scanf("%lf",&Q[x]);}
//       printf("Addition:\n");	
//       dq_op_add(O,P,Q);
//       dq_print(O);
//       printf("Subtraction:\n");
//       dq_op_sub(O,P,Q);
//       dq_print(O);
//       printf("Multiplication:\n");
//       dq_op_mul(O,P,Q);
//       dq_print(O);
//       printf("Conjugate of first dual quaternion:\n");
//       dq_cr_conj(O,P);
//       dq_print(O);
//       printf("Conjugate of second dual quaternion:\n");
//       dq_cr_conj(O,Q);
//       dq_print(O);
//       printf("Normalized form of first dual quaternion:\n");
//       normalize(O,P);
//       dq_print(O);
//       break;
//    }
//    case 2:
//    {
//       printf("enter the initial position\n");
//       for(x=0;x<3;x++)
//          scanf("%lf",&s[x]);
//       printf("enter the displacement\n");
//       for(x=0;x<3;x++)
//          scanf("%lf",&c[x]);
//       printf("Pure Translation:\n");
//       ptran(O,s,c);
//       dq_print(O);
//       break;
//    }
//    case 3:
//    {
//       printf("enter the initial position\n");
//       for(x=0;x<3;x++)
//          scanf("%lf",&s[x]);
//       printf("enter the roll,pitch,yaw angles\n");
//       for(x=0;x<3;x++)
//          scanf("%lf",&c[x]);
//       printf("Pure Rotation:\n");
//       prot(O,s,c[0],c[1],c[2]);
//       dq_print(O);
//       break;
//    }

//    case 4:
//    {
//       printf("enter the initial position\n");
//       for(x=0;x<3;x++)
//          scanf("%lf",&s[x]);
//       printf("enter the roll,pitch,yaw angles\n");
//       for(x=0;x<3;x++)
//          scanf("%lf",&c[x]);
//       printf("enter the displacement\n");
//       for(x=0;x<3;x++)
//          scanf("%lf",&d[x]);
//       printf("Transformation: Translation+Rotation\n");
//       transf(O,s,d,c[0],c[1],c[2]);
//       dq_print(O);
//       break;
//    }
//    }
// }}
