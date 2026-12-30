#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "chassis_math.h"

static void near(float actual, float expected)
{
    assert(isfinite(actual));
    assert(fabsf(actual - expected) < 0.0001f);
}

static void expect4(const float wheel[4], float lf, float rf, float lb, float rb)
{
    near(wheel[0], lf);
    near(wheel[1], rf);
    near(wheel[2], lb);
    near(wheel[3], rb);
}

int main(void)
{
    float wheel[4];

    /* Standard Jetson body frame, order ID1/ID2/ID4/ID3. */
    ChassisOmniTranslation(1.0f, 0.0f, 1.0f, wheel);
    expect4(wheel, -1.0f, -1.0f, 1.0f, 1.0f);   /* forward */

    ChassisOmniTranslation(0.0f, 1.0f, 1.0f, wheel);
    expect4(wheel, 1.0f, -1.0f, 1.0f, -1.0f);   /* left */

    /* Proven remote forward is legacy_x=0, legacy_y=-1. */
    const float legacy_x = 0.0f, legacy_y = -1.0f;
    ChassisOmniTranslation(-legacy_y, -legacy_x, 1.0f, wheel);
    expect4(wheel, -1.0f, -1.0f, 1.0f, 1.0f);

    const float arm[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    ChassisOmniRotation(1.0f, arm, 1.0f, wheel);
    expect4(wheel, 1.0f, -1.0f, -1.0f, 1.0f);    /* CCW spin */

    /* Current remote full stick converted from rotor RPM to body m/s. */
    const float pi=3.14159265358979323846f;
    const float remote_full_input=ChassisRemoteFullStickInput(77.5f);
    const float remote_max=remote_full_input*2.0f*pi/(60.0f*19.0f*1000.0f);
    near(CHASSIS_NAV_MAX_SPEED_MPS,1.0912901f);
    near(remote_max,5.4366857f);
    near(CHASSIS_NAV_WHEEL_MAX_RPM,CHASSIS_WHEEL_MAX_RPM);
    float x=0, y=0;
    ChassisNavigationTranslation(&x,&y);
    near(x,0); near(y,0);
    x=-0.03f; y=0.04f;
    ChassisNavigationTranslation(&x,&y);
    near(x,-0.12f); near(y,0.16f);
    // Raised wheel cap must actually allow max navigation in every direction,
    // including the remote-equivalent maximum angular rate.
    const float projection=60.0f*19.0f/(2*pi*0.0775f*sqrtf(2));
    const float arm_m[4]={0.4145f,0.4145f,0.4145f,0.4145f};
    float remote_spin[4],nav_spin[4];
    const float legacy_arm[4]={414.5f*pi/180,414.5f*pi/180,414.5f*pi/180,414.5f*pi/180};
    const float remote_turn=ChassisRemoteSpinInput(77.5f,414.5f,0);
    ChassisOmniRotation(remote_turn,legacy_arm,1.0f/77.5f,remote_spin);
    ChassisOmniRotation(CHASSIS_NAV_MAX_YAW_RATE_RADPS,arm_m,projection,nav_spin);
    for (unsigned i=0;i<4;++i) assert(fabsf(fabsf(remote_spin[i])-9000)<0.002f);
    near(CHASSIS_NAV_MAX_YAW_RATE_RADPS,3.0155903f);
    for (unsigned angle=0;angle<360;++angle) {
        const float rad=angle*pi/180.0f;
        for (int speed_case=0;speed_case<3;++speed_case) {
            const float input_speed=speed_case==0 ? 0.01f : speed_case==1 ? CHASSIS_NAV_MAX_SPEED_MPS : 3;
            x=input_speed*cosf(rad); y=input_speed*sinf(rad);
            ChassisNavigationTranslation(&x,&y);
            const float expected=speed_case==0 ? 0.2f : CHASSIS_NAV_MAX_SPEED_MPS;
            near(hypotf(x,y),expected);
            near(x/expected,cosf(rad)); near(y/expected,sinf(rad));
            for (int spin_sign=-1;spin_sign<=1;++spin_sign) {
                float t[4],r[4],scale;
                ChassisOmniTranslation(x,y,projection,t);
                ChassisOmniRotation(spin_sign*CHASSIS_NAV_MAX_YAW_RATE_RADPS,arm_m,projection,r);
                near(ChassisMixWheels(t,r,CHASSIS_NAV_WHEEL_MAX_RPM,
                                     CHASSIS_SPIN_TRANSLATION_SHARE,wheel,&scale),1);
                near(scale,1);
                for (unsigned i=0;i<4;++i) assert(fabsf(wheel[i])<=CHASSIS_NAV_WHEEL_MAX_RPM);
            }
        }
    }

    float peak=0;
    for (unsigned angle=0;angle<360;++angle) {
        const float a=(float)angle*pi/180;
        for (unsigned sample=0;sample<3;++sample) {
            const float magnitude=sample==0 ? 1.0f : sample==1 ? 99000.0f : 400000.0f;
            x=magnitude*cosf(a);y=magnitude*sinf(a);
            ChassisRemoteTranslation(&x,&y);
            const float wanted=sample==0 ? 0.2f : magnitude/CHASSIS_REMOTE_UNITS_PER_MPS;
            assert(fabsf(hypotf(x,y)/CHASSIS_REMOTE_UNITS_PER_MPS-wanted)<0.00001f);
            assert(fabsf(x/hypotf(x,y)-cosf(a))<0.00001f);
            assert(fabsf(y/hypotf(x,y)-sinf(a))<0.00001f);
        }
        float t[4],r[4],scale;
        ChassisOmniTranslation(CHASSIS_NAV_MAX_SPEED_MPS*cosf(a),CHASSIS_NAV_MAX_SPEED_MPS*sinf(a),projection,t);
        ChassisOmniRotation(CHASSIS_NAV_MAX_YAW_RATE_RADPS,arm_m,projection,r);
        for (unsigned i=0;i<4;++i) peak=fmaxf(peak,fabsf(t[i]+r[i]));
        near(ChassisMixWheels(t,r,CHASSIS_WHEEL_MAX_RPM,CHASSIS_SPIN_TRANSLATION_SHARE,wheel,&scale),1);
        near(scale,1);
    }
    assert(peak>4624 && peak<4624.1f && peak<CHASSIS_WHEEL_MAX_RPM);
    unsigned reduced=0;
    float remote_peak=0;
    for (unsigned angle=0;angle<360;++angle) {
        const float a=(float)angle*pi/180;
        float t[4],r[4],translation_scale;
        ChassisOmniTranslation(remote_max*cosf(a),remote_max*sinf(a),projection,t);
        memcpy(r,remote_spin,sizeof(r));
        for (unsigned i=0;i<4;++i) remote_peak=fmaxf(remote_peak,fabsf(t[i]+r[i]));
        const float spin_scale=ChassisMixWheels(t,r,CHASSIS_REMOTE_WHEEL_MAX_RPM,
            CHASSIS_SPIN_TRANSLATION_SHARE,wheel,&translation_scale);
        assert(translation_scale>0 && translation_scale<=1);
        assert(spin_scale>=0 && spin_scale<=1);
        if (spin_scale<0.99999f) ++reduced;
        for (unsigned i=0;i<4;++i) assert(fabsf(wheel[i])<=CHASSIS_REMOTE_WHEEL_MAX_RPM+0.002f);
    }
    assert(remote_peak>21727 && remote_peak<21729 && reduced==360);
    x=y=0;ChassisRemoteTranslation(&x,&y);near(x,0);near(y,0);

    printf("PASS: no extra RC translation/spin ceiling; 9000rpm wheel mixing bounds %u directions; navigation peak %.3f unchanged, raw RC mixed peak %.3f.\n",reduced,peak,remote_peak);
    return 0;
}
