/*
 * Checks that the Dantzig LCP solver of ODE reports an internal error instead of returning NaN when the step it computes along
 * a constraint row is not a number.
 *
 * The plugin steps its own small ODE world: a free body with a unit mass and a unit inertia, driven by an angular motor whose
 * first two axes are the same and have the same target velocity, without constraint force mixing. The two rows of these axes
 * are identical, so the second one joins the active set with a zero pivot and the step along the third row is NaN. The solver
 * must stop with the current solution and report an internal error, which keeps the velocity of the body finite. It used to
 * apply the NaN step, which made the body velocity NaN.
 *
 * The plugin sends to the controller whether the body velocity is finite and the number of LCP errors reported by ODE.
 */

#include <math.h>
#include <stdarg.h>

#include <ode/ode.h>
#include <plugins/physics.h>

static double result[2];  // body velocity finite (1) or not (0), number of LCP errors
static int lcp_errors = 0;

static void count_lcp_errors(int errnum, const char *msg, va_list ap) {
  if (errnum == d_ERR_LCP)
    ++lcp_errors;
}

void webots_physics_init() {
  dWorldID world = dWorldCreate();
  dWorldSetGravity(world, 0.0, 0.0, 0.0);
  dWorldSetCFM(world, 0.0);

  dBodyID body = dBodyCreate(world);
  dMass mass;
  dMassSetParameters(&mass, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 0.0, 0.0, 0.0);
  dBodySetMass(body, &mass);

  dJointID motor = dJointCreateAMotor(world, 0);
  dJointAttach(motor, body, 0);
  dJointSetAMotorMode(motor, dAMotorUser);
  dJointSetAMotorNumAxes(motor, 3);
  dJointSetAMotorAxis(motor, 0, 1, 1.0, 0.0, 0.0);
  dJointSetAMotorAxis(motor, 1, 1, 1.0, 0.0, 0.0);
  dJointSetAMotorAxis(motor, 2, 1, 0.0, 1.0, 0.0);
  static const int velocity[3] = {dParamVel, dParamVel2, dParamVel3};
  static const int fmax[3] = {dParamFMax, dParamFMax2, dParamFMax3};
  static const int cfm[3] = {dParamCFM, dParamCFM2, dParamCFM3};
  for (int i = 0; i < 3; ++i) {
    dJointSetAMotorParam(motor, velocity[i], 1.0);
    dJointSetAMotorParam(motor, fmax[i], 1000.0);  // never reached
    dJointSetAMotorParam(motor, cfm[i], 0.0);
  }

  dMessageFunction *const webots_message_handler = dGetMessageHandler();
  dSetMessageHandler(count_lcp_errors);
  dWorldStep(world, 0.008);
  dSetMessageHandler(webots_message_handler);

  const dReal *v = dBodyGetLinearVel(body);
  const dReal *w = dBodyGetAngularVel(body);
  result[0] = isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]) && isfinite(w[0]) && isfinite(w[1]) && isfinite(w[2]);
  result[1] = lcp_errors;

  dJointDestroy(motor);
  dBodyDestroy(body);
  dWorldDestroy(world);
}

void webots_physics_step() {
  dWebotsSend(1, result, sizeof(result));
}

int webots_physics_collide(dGeomID g1, dGeomID g2) {
  return 0;
}

void webots_physics_cleanup() {
}
