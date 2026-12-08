/* Synthetic S-course + transverse bars, NOT a measured reconstruction of the PDF.
 * Exercise the real control code using quantized encoders and unequal wheel plants.
 * This does not model floor slip, electrical interfaces, load, or PCB routing.
 */
#include "robot.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define PI_D 3.14159265358979323846
static double course(double x){
    if(x<0.20)return 0;
    if(x<0.47)return 0.085*(1-cos(PI_D*(x-0.20)/0.27));
    return 0.17*cos(PI_D*(x-0.47)/0.47);
}
static uint8_t sensors(double x,double y,double yaw, double lead){
    uint8_t mask=0;
    for(unsigned i=0;i<8;i++){
        double lateral=(3.5-(double)i)*0.011;
        double px=x+lead*cos(yaw)-lateral*sin(yaw),py=y+lead*sin(yaw)+lateral*cos(yaw);
        double slope=(course(px+0.001)-course(px-0.001))/0.002;
        bool black=fabs(py-course(px))<0.0125*sqrt(1+slope*slope);
        for(unsigned station=0;station<5;station++){
            double sx=0.47+0.47*station;
            black|=fabs(px-sx)<0.01&&fabs(py-course(sx))<0.060;
        }
        if(black)mask|=(uint8_t)(1u<<i);
    }
    return mask;
}
int main(int argc,char **argv){
    double lead=argc>1?strtod(argv[1],NULL):0.183;
    double gain_perturbation=argc>2?strtod(argv[2],NULL):1.0;
    double right_drift=argc>3?strtod(argv[3],NULL):0.0;
    Params p;params_defaults(&p);
    if(!p.calibrated){
        for(unsigned i=0;i<4;i++)p.cpr[i]=1560;
        p.calibrated=true;
    }
    Robot r;RobotInput in={0};RobotOutput out={0};robot_init(&r,&p,0);
    double x=0,y=course(lead),yaw=0,vel[4]={0},fraction[4]={0};
    const double gain[4]={1.00,0.94,1.06,0.98};
    in.black_mask=sensors(x,y,yaw,lead);in.gray_frame=1;
    if(!robot_start(&r,&in)){fprintf(stderr,"SIM START FAIL\n");return 1;}
    FILE *log=fopen("route_sim.csv","w");
    if(log)fprintf(log,"time_s,body_forward_m,body_left_m,yaw_rad,sensor_error_m,state,markers\n");
    double max_error=0,square_error=0,max_yaw=0;unsigned frames=0,stops=0;
    uint32_t stopped_at=0;
    RobotState previous=FOLLOW;
    for(unsigned tick=1;tick<7500;tick++){
        for(unsigned i=0;i<4;i++){
            double duty=out.enabled?out.duty[i]:0;
            double desired=fabs(duty)>0.08?copysign((fabs(duty)-0.08)/0.8,duty):0;
            desired*=gain[i]*gain_perturbation;
            vel[i]+=(desired-vel[i])*(0.01/0.12);
            fraction[i]+=vel[i]*0.01/(PI_D*p.wheel_diameter_m)*p.cpr[i]*p.encoder_sign[i];
            in.encoder_delta[i]=(int32_t)fraction[i];fraction[i]-=in.encoder_delta[i];
        }
        float wheels[4];for(unsigned i=0;i<4;i++)wheels[i]=(float)vel[i];
        float bx,by,bw;mecanum_forward(wheels,(p.wheelbase_m+p.track_m)*0.5f,&bx,&by,&bw);
        bw-=(float)(right_drift*bx/((p.wheelbase_m+p.track_m)*0.5));
        x+=((double)bx*cos(yaw)-(double)by*sin(yaw))*0.01;
        y+=((double)bx*sin(yaw)+(double)by*cos(yaw))*0.01;yaw+=(double)bw*0.01;
        in.now_ms=tick*10;in.gray_ms=in.now_ms;in.gray_frame++;
        in.black_mask=sensors(x,y,yaw,lead);
        if(p.finish_black_ms && x+lead*cos(yaw)>=2.51)in.black_mask=UINT8_MAX;
        robot_step(&r,&in,&out);
        if(r.state==AT_STATION && previous!=AT_STATION)stopped_at=in.now_ms;
        if(previous==AT_STATION && r.state!=AT_STATION && p.station_pause_ms){
            if(in.now_ms-stopped_at!=p.station_pause_ms || !out.enabled){
                fprintf(stderr,"SIM FAIL invalid station dwell\n");
                if(log)fclose(log);
                return 1;
            }
            stops++;
        }
        previous=r.state;
        max_yaw=fmax(max_yaw,fabs(yaw));
        double error=y+lead*sin(yaw)-course(x+lead*cos(yaw));
        if(fabs(error)>max_error)max_error=fabs(error);
        square_error+=error*error;frames++;
        if(log&&tick%10==0)fprintf(log,"%.2f,%.5f,%.5f,%.5f,%.5f,%s,%u\n",tick*0.01,x,y,yaw,error,state_name(r.state),r.marker_count);
        if(r.state==FAULT){fprintf(stderr,"SIM FAIL t=%.2f x=%.3f fault=%s mask=%02X\n",tick*0.01,x,fault_name(r.fault),in.black_mask);if(log)fclose(log);return 1;}
        if(r.state==DONE){
            if(log)fclose(log);
            unsigned expected_markers=p.finish_black_ms?6:5;
            unsigned expected_stops=p.stop_at_markers&&p.station_pause_ms?expected_markers:0;
            if(expected_stops && p.finish_after_markers && p.finish_offset_m==0.0f)expected_stops--;
            bool pass=r.marker_count==expected_markers&&stops==expected_stops&&max_error<0.042&&x+lead*cos(yaw)>2.34;
            printf("SIM %s lead=%.3f gain=%.2f duration=%.2fs markers=%u timed_stops=%u max_error=%.2fmm rms=%.2fmm max_yaw=%.2fdeg\n",
                pass?"PASS":"FAIL",lead,gain_perturbation,tick*0.01,r.marker_count,stops,
                max_error*1000,sqrt(square_error/frames)*1000,max_yaw*180/PI_D);
            return pass?0:1;
        }
    }
    if(log)fclose(log);
    fprintf(stderr,"SIM FAIL timeout\n");return 1;
}
