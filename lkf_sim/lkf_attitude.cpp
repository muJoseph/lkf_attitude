// Automatically generated C++ file on Sun Nov 22 19:42:06 2026
//
// To build with Digital Mars C++ Compiler:
//
//    dmc -mn -WD -o lkf_attitude.cpp kernel32.lib


/////////////////////////////////////////////////////////////////////
// Include
/////////////////////////////////////////////////////////////////////

#include <malloc.h>
#include <float.h>
#include <string.h>

// QSPICE builds this one .cpp into the DLL, so the driver sources are included
// here as a single translation unit to prevent linker errors.
extern "C" {
#include "lkf_attitude.h"
#include "lkf_attitude.c"
#include "lkf_imu_lite.c"
#include "lkf.c"
#include "la_tb_lite.c"
#include "estimate_variance.c"
#include "autocovariance.c"
#include "tilt_angle.c"
}

/////////////////////////////////////////////////////////////////////
// Extern functions
/////////////////////////////////////////////////////////////////////

extern "C" __declspec(dllexport) int (*Display)(const char *format, ...) = 0; // works like printf()
extern "C" __declspec(dllexport) const double *DegreesC                  = 0; // pointer to current circuit temperature

union uData
{
   bool b;
   char c;
   unsigned char uc;
   short s;
   unsigned short us;
   int i;
   unsigned int ui;
   float f;
   double d;
   long long int i64;
   unsigned long long int ui64;
   char *str;
   unsigned char *bytes;
};

// int DllMain() must exist and return 1 for a process to load the .DLL
// See https://docs.microsoft.com/en-us/windows/win32/dlls/dllmain for more information.
int __stdcall DllMain(void *module, unsigned int reason, void *reserved) { return 1; }

// #undef pin names lest they collide with names in any header file(s) you might include.
#undef ax
#undef ay
#undef az
#undef clk
#undef rst
#undef gx
#undef gy
#undef phi_var
#undef theta_var
#undef err
#undef theta_pitch
#undef phi_roll

/////////////////////////////////////////////////////////////////////
// Context
/////////////////////////////////////////////////////////////////////

typedef struct _lkf_attitude_sim_ctx
{
   bool                 clk_n1;     // clk[n-1], last clock state
   bool                 rst_n1;     // rst[n-1], last reset state
   float                nis_roll;   // Last NIS (roll), held between clock edges like est
   float                nis_pitch;  // Last NIS (pitch), held between clock edges like est
   bool                 ready;      // True once lkf_attitude_init() succeeded
   double               T;          // Sample period handed to the filter, sec
   unsigned short       err;        // Last driver return code, 0 is no error
   lkf_attitude_est_t   est;        // Attitude estimations held between clock edges
   lkf_attitude_t       att;        // Attitude driver (Kalman filter (lkf) + variance windows)

}lkf_attitude_sim_ctx_t;

// Load the initial conditions into the estimation struct on init/reset so outputs
// show the filter's starting point before the first clock edge
static void load_est_from_init_cond( lkf_attitude_sim_ctx_t *ctx )
{
   ctx->est.phi_roll_deg         = ctx->att.initCond.phi0;
   ctx->est.theta_pitch_deg      = ctx->att.initCond.theta0;
   ctx->est.phi_roll_var_deg2    = ctx->att.initCond.phi_var;
   ctx->est.theta_pitch_var_deg2 = ctx->att.initCond.theta_var;

}// load_est_from_init_cond

// Pin order follows the symbol: inputs first, then the T parameter, then outputs.
extern "C" __declspec(dllexport) void lkf_attitude(lkf_attitude_sim_ctx_t **opaque, double t, union uData *data)
{
   float           ax          = data[ 0].f ; // input, accel x, g
   float           ay          = data[ 1].f ; // input, accel y, g
   float           az          = data[ 2].f ; // input, accel z, g
   bool            clk         = data[ 3].b ; // input
   bool            rst         = data[ 4].b ; // input
   float           gx          = data[ 5].f ; // input, gyro x, deg/s
   float           gy          = data[ 6].f ; // input, gyro y, deg/s
   double          T           = data[ 7].d ; // input parameter, sample period, sec
   bool            accel_gate  = data[ 8].b ; // input, accelerometer gate
   float          &phi_var     = data[ 9].f ; // output, deg^2
   float          &theta_var   = data[10].f ; // output, deg^2
   unsigned short &err         = data[11].us; // output
   float          &theta_pitch = data[12].f ; // output, deg
   float          &phi_roll    = data[13].f ; // output, deg
   float          &nis_roll    = data[14].f ; // output, NIS for roll
   float          &nis_pitch   = data[15].f ; // output, NIS for pitch

   // float           ax          = data[ 0].f ; // input, accel x, g
   // float           ay          = data[ 1].f ; // input, accel y, g
   // float           az          = data[ 2].f ; // input, accel z, g
   // bool            clk         = data[ 3].b ; // input
   // bool            rst         = data[ 4].b ; // input
   // float           gx          = data[ 5].f ; // input, gyro x, deg/s
   // float           gy          = data[ 6].f ; // input, gyro y, deg/s
   // double          T           = data[ 7].d ; // input parameter, sample period, sec
   // bool            accel_gate  = data[ 8].b ; // input, accelerometer gate
   // float          &phi_var     = data[ 9].f ; // output, deg^2
   // float          &theta_var   = data[10].f ; // output, deg^2
   // unsigned short &err         = data[11].us; // output
   // float          &theta_pitch = data[12].f ; // output, deg
   // float          &phi_roll    = data[13].f ; // output, deg


   // Create/init local context
   if(!*opaque)
   {
      *opaque = (lkf_attitude_sim_ctx_t *) malloc(sizeof(lkf_attitude_sim_ctx_t));

      if(*opaque)
      {
         lkf_attitude_sim_ctx_t *ctx = *opaque;
         memset(ctx, 0, sizeof(lkf_attitude_sim_ctx_t));

         // Validate sampled period input parameter before passing to underlying
         // LKF context
         if( (T > 0.0) && (T <= DBL_MAX) )
         {
            lkf_attitude_cfg_t cfg;
            cfg.T = (float)T;
            cfg.accel_gate = accel_gate;
            ctx->T = T;

            // Init the low-level LKF context
            ctx->err = (unsigned short)lkf_attitude_init( &ctx->att, &cfg );
            ctx->ready = (ctx->err == PLATFORM_ERR_NONE);
         }
         else
         {
            ctx->err = (unsigned short)PLATFORM_ERR_INV_PARAM;
         }


         // Check if underlying lkf driver initialized successfully
         if( ctx->ready )
         {
            // Load the initial conditions into the LKF
            load_est_from_init_cond( ctx );
            Display("lkf_attitude: T=%0.6f s\n", T );
            Display("lkf_attitude: accel_gate=%s\n", accel_gate ? "enabled" : "disabled");
         }
         else
         {
            Display("lkf_attitude: Init failed! err=%u\n", (unsigned int)ctx->err );
         }

      }
   }

   // Abort immediately if local context not passed correctly into lkf_attitude()
   lkf_attitude_sim_ctx_t *ctx = *opaque;
   if(!ctx)
   {
      return;
   }

   // Run ready, run the LKF for attitude estimation
   if( ctx->ready )
   {
      // Reset lkf driver on reset line rising edge
      if( rst && !ctx->rst_n1 )
      {
         // Reset LKF and load with initial conditions
         ctx->err = (unsigned short)lkf_attitude_reset( &ctx->att );
         load_est_from_init_cond( ctx );
         // Clear held NIS so pins do not keep a pre-reset d^2 until the next clock
         ctx->nis_roll  = 0.0f;
         ctx->nis_pitch = 0.0f;
      }

      // Run lkf driver on rising edge of clock line
      if( clk && !ctx->clk_n1 )
      {
         lkf_attitude_sample_t sample;
         sample.accel_xyz[X_AXIS_IDX] = ax;
         sample.accel_xyz[Y_AXIS_IDX] = ay;
         sample.accel_xyz[Z_AXIS_IDX] = az;
         sample.gx_dps                = gx;
         sample.gy_dps                = gy;

         // lkf_attitude_step() does the following:
         // 1. Run LKF predict using the gyroscope angular velocity measurement (XY axes)
         // 2. Compute the tilt angles, phi and theta, from the accelerometer linear acceleration measurements (XYZ axes)
         // 3. Perform gating on accelerometer prediction ( accel_gate == true )
         // 4. Run LKF update/correction using the tilt angles computed from the accelerometer data
         ctx->err = (unsigned short)lkf_attitude_step( &ctx->att, &sample, &ctx->est );
         // Latch NIS into the sim context so pins hold the last filter-step value
         // between QSPICE timesteps (same pattern as est). Do not write 0 off-edge.
         lkf_attitude_diagnostic_t *pDiag = lkf_attitude_get_diagnostic_handle( &ctx->att );
         if( pDiag )
         {
            ctx->nis_roll  = pDiag->NIS_roll;
            ctx->nis_pitch = pDiag->NIS_pitch;
         }
      } // if( clk && !ctx->clk_n1 )
   }

   // Update edge state for next invocation
   ctx->clk_n1 = clk;
   ctx->rst_n1 = rst;

   // Write to output of schematic block
   phi_roll    = ctx->est.phi_roll_deg;
   theta_pitch = ctx->est.theta_pitch_deg;
   phi_var     = ctx->est.phi_roll_var_deg2;
   theta_var   = ctx->est.theta_pitch_var_deg2;
   err         = ctx->err;
   nis_roll    = ctx->nis_roll;
   nis_pitch   = ctx->nis_pitch;
}// lkf_attitude

/////////////////////////////////////////////////////////////////////
// Optional DLL Callbacks
/////////////////////////////////////////////////////////////////////

// Default minimum time-step
static const double DEFAULT_TTOL = 10e-12;  // 10 ps

// From help doc: MaxExtStepSize(), allows you to strategize a maximum time step given the
// state of your module and the simulation time.
extern "C" __declspec(dllexport) double MaxExtStepSize(lkf_attitude_sim_ctx_t *inst, double t)
{
   // Keep at least two steps per sample period so the PWL sensor inputs are
   // followed closely when the clock edge is taken. Falls back to 1 ms before init.
   if( inst && inst->ready )
   {
      return inst->T * 0.5;
   }


   return 1e-3;    // 1 ms
}// MaxExtStepSize


// From help doc: Trunc(), allows you to tactically reduce a specific timestep for the current state, input vector, simulation time.
// The boilerplate version copies the instance and calls the evaluation function to see
// if anything changed. That is not safe here: a copy of the context still points at the
// same filter matrices on the heap, so a trial call would advance the real filter.
// Instead the pins are checked directly for the same trigger, a clock or reset rising edge.
extern "C" __declspec(dllexport) void Trunc(lkf_attitude_sim_ctx_t *inst, double t, union uData *data, double *timestep)
{
   if( inst && (*timestep > DEFAULT_TTOL) )
   {
      const bool clk = data[3].b;
      const bool rst = data[4].b;

      if( (clk && !inst->clk_n1) || (rst && !inst->rst_n1) )
      {
         *timestep = DEFAULT_TTOL;    // rising edge, reduce timestep to TTOL
      }
   }

}// Trunc


extern "C" __declspec(dllexport) void Destroy(lkf_attitude_sim_ctx_t *inst)
{
   if( inst )
   {
      // Release the driver's heap buffers (LKF matrices and variance windows).
      lkf_attitude_deInit( &inst->att );
   }

   free(inst);
}// Destroy
