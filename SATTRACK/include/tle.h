#include <stdio.h>
#include <windows.h>
#include <stdbool.h>

#ifndef _TLE_H_
#define _TLE_H_


#define ACU_SW_PART_NUM "PN-0001"
#define ACU_SW_VERSION  "SW-V001"

//#define PI 3.14159265358979323846
 //#define RAD (PI/180.0) 
 //#define DEG (180.0/PI) 
 //double deg2rad(double d) { return d * RAD; } 
 //double rad2deg(double r) { return r * DEG;}

#define TIMER_LOOP_INTERVAL 100 //100 msec
#define	km2mi		0.621371		/* km to miles */
#define deg2rad		1.745329251994330E-2	/* Degrees to radians */
#define pi		3.14159265358979323846	/* Pi */
#define pio2		1.57079632679489656	/* Pi/2 */
#define x3pio2		4.71238898038468967	/* 3*Pi/2 */
#define twopi		6.28318530717958623	/* 2*Pi  */
#define e6a		1.0E-6
#define tothrd		6.6666666666666666E-1	/* 2/3 */
#define xj2		1.0826158E-3		/* J2 Harmonic (WGS '72) */
#define xj3		-2.53881E-6		/* J3 Harmonic (WGS '72) */   
#define xj4		-1.65597E-6		/* J4 Harmonic (WGS '72) */
#define xke		7.43669161E-2
#define xkmper		6.378137E3		/* WGS 84 Earth radius km */
#define xmnpda		1.44E3			/* Minutes per day */
#define ae		1.0
#define ck2		5.413079E-4
#define ck4		6.209887E-7
#define f		3.35281066474748E-3	/* Flattening factor */
#define ge		3.986008E5 	/* Earth gravitational constant (WGS '72) */
#define s		1.012229
#define qoms2t		1.880279E-09
#define secday		8.6400E4	/* Seconds per day */
#define omega_E		1.00273790934	/* Earth rotations/siderial day */
#define omega_ER	6.3003879	/* Earth rotations, rads/siderial day */
#define zns		1.19459E-5
#define c1ss		2.9864797E-6
#define zes		1.675E-2
#define znl		1.5835218E-4
#define c1l		4.7968065E-7
#define zel		5.490E-2
#define zcosis		9.1744867E-1
#define zsinis		3.9785416E-1
#define zsings		-9.8088458E-1
#define zcosgs		1.945905E-1
#define zcoshs		1
#define zsinhs		0
#define q22		1.7891679E-6
#define q31		2.1460748E-6
#define q33		2.2123015E-7
#define g22		5.7686396
#define g32		9.5240898E-1
#define g44		1.8014998
#define g52		1.0508330
#define g54		4.4108898
#define root22		1.7891679E-6
#define root32		3.7393792E-7
#define root44		7.3636953E-9
#define root52		1.1428639E-7
#define root54		2.1765803E-9
#define thdt		4.3752691E-3
#define rho		1.5696615E-1
#define mfactor		7.292115E-5
#define sr		6.96000E5	/* Solar radius - km (IAU 76) */
#define AU		1.49597870691E8	/* Astronomical unit - km (IAU 76) */

/* Entry points of Deep() */

#define dpinit   1 /* Deep-space initialization code */
#define dpsec    2 /* Deep-space secular code        */
#define dpper    3 /* Deep-space periodic code       */

/* Flow control flag definitions */

#define ALL_FLAGS              -1
#define SGP_INITIALIZED_FLAG   0x000001	/* not used */
#define SGP4_INITIALIZED_FLAG  0x000002
#define SDP4_INITIALIZED_FLAG  0x000004
#define SGP8_INITIALIZED_FLAG  0x000008	/* not used */
#define SDP8_INITIALIZED_FLAG  0x000010	/* not used */
#define SIMPLE_FLAG            0x000020
#define DEEP_SPACE_EPHEM_FLAG  0x000040
#define LUNAR_TERMS_DONE_FLAG  0x000080
#define NEW_EPHEMERIS_FLAG     0x000100	/* not used */
#define DO_LOOP_FLAG           0x000200
#define RESONANCE_FLAG         0x000400
#define SYNCHRONOUS_FLAG       0x000800
#define EPOCH_RESTART_FLAG     0x001000
#define VISIBLE_FLAG           0x002000
#define SAT_ECLIPSED_FLAG      0x004000


void solar_position(double lat, double lon, int year, int month, int day, double hourUTC, double *azimuth, double *elevation);
//
void TLE_TRACKING(void);
//
void Calc_My_Sats(void);
//
INT16 STANDBY_MODE(void);
//
INT16 MAN_POINT_MODE(void);


void add_data(float f_data, char *data);
int limits_check(unsigned char uc_axis, int i_rate);
unsigned char  detect_programmable_limits(void);
unsigned char  get_limit_switches(void);
void   correct_per_prog_lims(unsigned char plim_flag);
int Calc_AzEl_Offset(float f_yaw, float f_pitch, float f_roll);
void ReadAngles(void);
int Read_BIT(int);
void SetBandwidth(void);
void SetResolution(void);
void rdc_setup(void);
double Sqr(double arg);
double ArcSin(double arg);
double AcTan(double sinx, double cosx);
double Degrees(double arg);
/* Global Variables */
extern struct  time tm;

typedef struct sat_tle
	{
	   int space;
       char line1[70];
	   char line2[70];
	   char name[25];
 	   long catnum;
	   long setnum;
	   char designator[10];
 	   int year;
	   double refepoch;
	   double incl;
	   double raan;
	   double eccn;
	   double argper;
	   double meanan;
	   double meanmo;
	   double drag;
	   double nddot6;
  	   double bstar;
	   long orbitnum;

	}sat_tle;
struct GTH_DAT
	{
	   char callsign[17];
	   double stnlat;
	   double stnlong;
	   int stnalt;
	   float utc_offset;
	 };

/** Type definitions **/

/* Two-line-element satellite orbital data
   structure used directly by the SGP4/SDP4 code. */

typedef struct	{
	double  epoch, xndt2o, xndd6o, bstar, xincl, xnodeo, eo, omegao, xmo, xno, gsto;
 		   int	   elset, space;
 		   char	   sat_name[29], idesg[9];
		   long catnr, revnum;
	        	}  tle_t; 

/* Geodetic position structure used by SGP4/SDP4 code. */

typedef struct	{
		   double lat, lon, alt, theta;
		}  geodetic_t;

/* General three-dimensional vector structure used by SGP4/SDP4 code. */

typedef struct	{
		   double x, y, z, w;
		}  vector_t;

/* Common arguments between deep-space functions used by SGP4/SDP4 code. */

typedef struct	{
		   	   /* Used by dpinit part of Deep() */
		   double  eosq, sinio, cosio, betao, aodp, theta2,
			   sing, cosg, betao2, xmdot, omgdot, xnodot, xnodp;
	   
			   /* Used by dpsec and dpper parts of Deep() */
		   double  xll, omgadf, xnode, em, xinc, xn, t;
    
		 	   /* Used by thetg and Deep() */
		   double  ds50;
		}  deep_arg_t;

/* Global structure used by SGP4/SDP4 code. */
float BintoDec(int Binary);
void calc_ang(float ang, unsigned char *c_ang);
void names(void);
int far check_new_cmd( void);
void ClearFlag(int flag);
void SingleTrack(int x);
double double_value(char *c1, int pos, int len);
char KepCheck(char *line1, char *line2);
char AosHappens(int x);
char Geostationary(int x);
void New_Calc(void);
char getTleData(char *name , char *line1, char *line2);
char ReadDataFiles(void);
char ReadObsFiles(void);
void PreCalc(int x);
void select_ephemeris(tle_t *tle);
double Julian_Date(int year, int mon, int day, int hr, int minute, double sec);
double  gstime(double jdut1);
double Delta_ET(double year);
int Calc_TZ(double user_long);
void SDP4(double tsince, tle_t * tle, vector_t * pos, vector_t * vel);
void SGP4(double tsince, tle_t *tle, vector_t *pos, vector_t *vel);
void Calc_Sun_Pos(void);

void Calculate_Obs(double time, vector_t *pos, vector_t *vel, geodetic_t *geodetic, vector_t *obs_set);
void Calculate_LatLonAlt(double time, vector_t *pos,  geodetic_t *geodetic);

double Julian_Date_of_Epoch(double epoch);
int isFlagSet(int flag);
int isFlagClear(int flag);
void SetFlag(int flag);
void ClearFlag(int flag);

void Convert_Sat_State(vector_t *pos, vector_t *vel);
double Modulus(double arg1, double arg2);

int isFlagClear(int flag);
void SetFlag(int flag);
void ClearFlag(int flag);
/* Remaining SGP4/SDP4 code follows... */

double Frac(double arg);
int Round(double arg);
double Int(double arg);


int Sign(double arg);
double Sqr(double arg);
double Cube(double arg);
double Radians(double arg);
double Degrees(double arg);
double ArcSin(double arg);
double ArcCos(double arg);
void Magnitude(vector_t *v);
void Vec_Add(vector_t *v1, vector_t *v2, vector_t *v3);
void Vec_Sub(vector_t *v1, vector_t *v2, vector_t *v3);
void Scalar_Multiply(double k, vector_t *v1, vector_t *v2);
void Scale_Vector(double k, vector_t *v);
double Dot(vector_t *v1, vector_t *v2);
double Angle(vector_t *v1, vector_t *v2);
void Cross(vector_t *v1, vector_t *v2 ,vector_t *v3);
void Normalize(vector_t *v);
double AcTan(double sinx, double cosx);
double FMod2p(double x);



#endif  /* _TLE_H_ */
