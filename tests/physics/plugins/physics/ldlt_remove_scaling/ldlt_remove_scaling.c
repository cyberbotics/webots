/*
 * Checks that dLDLTRemove() keeps the LDLT factorization of a badly scaled matrix accurate. The Dantzig LCP solver of ODE
 * calls it whenever a constraint row leaves the active set (a joint stop or a friction row that lets go). The diagonal of
 * the LCP matrix grows as bodies get lighter and their inertias smaller, and it spans about ten decades for a small insect
 * robot: with an inaccurate update, the solver returned NaN for every constraint and the whole robot went NaN.
 *
 * The plugin factors symmetric positive definite matrices whose diagonal spans up to 16 decades, removes each row in turn
 * and compares the updated factorization with the matrix without that row. It sends the largest scaled error, the number
 * of updated factorizations with a non-positive pivot and the number of cases to the controller.
 */

#include <math.h>
#include <stdbool.h>
#include <string.h>

#include <ode/ode.h>
#include <plugins/physics.h>

#define N 12
#define NSKIP 12  // dPAD(N)
#define N_SPREADS 5

static const double spreads[N_SPREADS] = {1e6, 1e10, 1e12, 1e14, 1e16};
static double result[3];  // largest scaled error, factorizations with a non-positive pivot, cases

static unsigned long long random_state = 88172645463325252ULL;

static double random_uniform() {  // xorshift64, deterministic
  random_state ^= random_state << 13;
  random_state ^= random_state >> 7;
  random_state ^= random_state << 17;
  return (random_state >> 11) * (1.0 / 9007199254740992.0);
}

// A = S C S, with C = B B^T / N + I / 2 (well conditioned) and the diagonal of S spanning 1 to sqrt(spread)
static void build_matrix(double spread, dReal A[N][N]) {
  double B[N][N], s[N];
  for (int i = 0; i < N; ++i) {
    for (int j = 0; j < N; ++j)
      B[i][j] = random_uniform() - 0.5;
    s[i] = sqrt(pow(spread, (double)((i * 7) % N) / (N - 1)));
  }
  for (int i = 0; i < N; ++i) {
    for (int j = 0; j < N; ++j) {
      double c = (i == j) ? 0.5 : 0.0;
      for (int k = 0; k < N; ++k)
        c += B[i][k] * B[j][k] / N;
      A[i][j] = s[i] * c * s[j];
    }
  }
}

static void check_removal(dReal A[N][N], int r, double *max_error, int *non_positive) {
  dReal L[N * NSKIP], d[N];
  memset(L, 0, sizeof(L));
  for (int i = 0; i < N; ++i) {
    for (int j = 0; j <= i; ++j)
      L[i * NSKIP + j] = A[i][j];
  }
  dFactorLDLT(L, d, N, NSKIP);
  dReal *rows[N];
  int p[N];
  for (int i = 0; i < N; ++i) {
    rows[i] = A[i];
    p[i] = i;
  }
  dLDLTRemove(rows, p, L, d, N, N, r, NSKIP);

  // L D L^T must equal A without row and column r (d holds the reciprocals of D)
  int index[N - 1];
  for (int i = 0, k = 0; i < N; ++i) {
    if (i != r)
      index[k++] = i;
  }
  bool positive = true;
  for (int i = 0; i < N - 1; ++i) {
    if (!(d[i] > 0.0))
      positive = false;
    for (int j = 0; j <= i; ++j) {
      double value = 0.0;
      for (int k = 0; k <= j; ++k) {
        const double li = (k == i) ? 1.0 : L[i * NSKIP + k];
        const double lj = (k == j) ? 1.0 : L[j * NSKIP + k];
        value += li * lj / d[k];
      }
      const double a = A[index[i]][index[j]];
      const double error = fabs(value - a) / sqrt(A[index[i]][index[i]] * A[index[j]][index[j]]);
      if (!(error <= *max_error))  // also catches NaN
        *max_error = error;
    }
  }
  if (!positive)
    ++*non_positive;
}

void webots_physics_init() {
  double max_error = 0.0;
  int non_positive = 0, cases = 0;
  for (int s = 0; s < N_SPREADS; ++s) {
    dReal A[N][N];
    build_matrix(spreads[s], A);
    for (int r = 0; r < N; ++r, ++cases)
      check_removal(A, r, &max_error, &non_positive);
  }
  result[0] = max_error;
  result[1] = non_positive;
  result[2] = cases;
}

void webots_physics_step() {
  dWebotsSend(1, result, sizeof(result));
}

int webots_physics_collide(dGeomID g1, dGeomID g2) {
  return 0;
}

void webots_physics_cleanup() {
}
