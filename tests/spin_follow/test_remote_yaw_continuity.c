#include <assert.h>
#include <stdio.h>
#include "remote_yaw_continuity.h"

int main(void)
{
    for (int sign=-1; sign<=1; sign+=2) {
        CameraYawHold hold={0}; RemoteYawContinuity state={0};
        float joint=0;
        for (unsigned i=0;i<400;++i) {
            joint-=sign*750*.005f;
            RemoteYawHoldStep(&hold,&state,1,10,joint,0,.005f,1000);
            assert(hold.tracking && !state.diagnostic.fault_latched);
            assert(hold.heading_target_deg==10);
        }
        assert(fabsf(hold.speed_feedforward_dps+sign*750)<.01f);
        /* Encoder arrival jitter: one raw derivative is 1100 dps, the next
         * compensates it. Four-cycle displacement remains 750 dps. */
        for (unsigned i=0;i<300;++i) {
            const float rate=sign*(i%4==0 ? 1100 : i%4==1 ? 400 : 750);
            joint-=rate*.005f;
            RemoteYawHoldStep(&hold,&state,1,10,joint,0,.005f,1000);
            assert(hold.heading_target_deg==10 && hold.tracking);
            assert(!state.diagnostic.fault_latched && fabsf(hold.speed_feedforward_dps)<=960);
        }
        assert(state.diagnostic.raw_rate_rejects>0 && state.diagnostic.reference_acquisitions==1);
        /* An isolated gross sample freezes FF and the anchor rather than
         * reacquiring the current IMU heading. */
        const float ff=hold.speed_feedforward_dps;
        joint-=sign*2000*.005f;
        RemoteYawHoldStep(&hold,&state,1,11,joint,0,.005f,1000);
        assert(state.diagnostic.sample_rejected && !state.diagnostic.fault_latched);
        assert(hold.speed_feedforward_dps==ff && hold.heading_target_deg==10);
        for (unsigned i=0;i<20 && !state.diagnostic.fault_latched;++i) {
            joint-=sign*2000*.005f;
            RemoteYawHoldStep(&hold,&state,1,11,joint,0,.005f,1000);
        }
        assert(state.diagnostic.fault_latched && state.diagnostic.last_reason==REMOTE_YAW_RATE_PERSISTENT);
        RemoteYawContinuityReset(&state,0);
        assert(state.diagnostic.fault_latched);
        RemoteYawHoldStep(&hold,&state,1,12,joint,0,.005f,1000);
        assert(hold.heading_target_deg==10);
        RemoteYawContinuityReset(&state,1);
        RemoteYawHoldStep(&hold,&state,1,12,joint,0,.005f,1000);
        assert(!state.diagnostic.fault_latched && hold.heading_target_deg==12);
    }
    for (unsigned cause=0;cause<3;++cause) {
        CameraYawHold hold={0};RemoteYawContinuity state={0};
        RemoteYawHoldStep(&hold,&state,1,0,0,0,.005f,1000);
        RemoteYawHoldStep(&hold,&state,cause!=0,cause==2 ? NAN:0,0,0,cause==1?.025f:.005f,1000);
        assert(state.diagnostic.fault_latched);
        assert(state.diagnostic.last_reason==(cause==0 ? REMOTE_YAW_IMU_INVALID :
            cause==1 ? REMOTE_YAW_BAD_DT : REMOTE_YAW_NONFINITE));
    }
    /* Navigation keeps the original immediate invalid-rate reset. */
    CameraYawHold nav={0};
    CameraYawHoldStep(&nav,1,0,0,0,.005f);
    CameraYawHoldStep(&nav,1,0,-10,0,.005f);
    assert(!nav.tracking && nav.speed_feedforward_dps==0);
    puts("PASS: RC reference survives isolated rate spikes, bounded window check/persistent fault latch; IMU/dt/nonfinite stop; navigation original reset.");
}
