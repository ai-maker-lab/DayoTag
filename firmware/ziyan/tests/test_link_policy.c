#include <assert.h>
#include "../src/micband_link_policy.h"

int main(void) {
  MicbandLinkPolicy state = {0};
  // Start already fast, negotiate slow. CNF alone cannot settle the goal.
  assert(!micband_link_request_due(&state, true, 6, 0, 0));
  const uint32_t t = UINT32_MAX - 1000;
  assert(micband_link_request_due(&state, false, 6, 0, t));
  assert(!micband_link_request_due(&state, false, 6, 0, t + 2999u));
  assert(micband_link_request_due(&state, false, 6, 0, t + 3000u));
  state.in_flight = false; // immediate refusal
  assert(!micband_link_request_due(&state, false, 6, 0, t + 8999u));
  assert(micband_link_request_due(&state, false, 6, 0, t + 9000u));
  micband_link_applied(&state, 32, 0); // interval alone is insufficient
  assert(!micband_link_request_due(&state, false, 32, 0, t + 20999u));
  assert(micband_link_request_due(&state, false, 32, 0, t + 21000u));
  for (unsigned i = 22; i < 3600; ++i)
    assert(!micband_link_request_due(&state, false, 32, 0, t + i * 1000u));
  assert(state.attempts == 4 && !state.in_flight);
  micband_link_applied(&state, 40, 4);
  assert(!micband_link_request_due(&state, false, 40, 4, 3600000));
  micband_link_applied(&state, 6, 0); // phone renegotiated later
  assert(micband_link_request_due(&state, false, 6, 0, 3600001));
  assert(state.attempts == 1);
  assert(!micband_link_request_due(&state, true, 6, 0, 3600002));
  assert(state.in_flight);
  micband_link_applied(&state, 24, 4);
  assert(micband_link_request_due(&state, true, 24, 4, 3603001));
  micband_link_applied(&state, 6, 0);
  assert(!micband_link_request_due(&state, true, 6, 0, 3603002));
  assert(!state.in_flight && !state.attempts);
  return 0;
}
