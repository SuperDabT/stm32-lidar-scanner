#include "track.h"
#include "detect.h"
#include <math.h>
#include <stdint.h>
#include <float.h>

#define PERSON_MIN_WIDTH_CM 20 /* Not 25: a person walking against the sweep
                                   direction looks narrower (23-24 cm seen in
                                   person_walking_slow.csv). Still well above
                                   noise blobs like chair legs (~5-15 cm). */
#define PERSON_MAX_WIDTH_CM 80
#define CONFIRM_GATE_CM 115
#define CONFIRM_MIN_MOVE_CM 25
#define CONFIRM_STATUE_S 5
#define TRACK_MAX_MISSES 3
#define TRACK_GATE_BASE_CM 40
#define TRACK_GATE_GROWTH_CM_S 25
#define MATCH_MIN_WIDTH_CM 10
#define MATCH_MAX_WIDTH_CM 110


#define HISTORY_MASK 0x0F  /* keep the 4 newest looks (bits 0-3) */




static track_t target;

static to_xy_t rejected_spot;



static void push_look(bool seen){
    target.look_history<<=1;
    target.look_history|=seen;
    target.look_history&=HISTORY_MASK;
}

static uint8_t count_hits(void){
    uint8_t hits=0;
    uint8_t mask=0;
    for(int i=0;i<4;i++){
        mask=1<<i;
        if((target.look_history&mask)>0){
            hits++;
        }
    }
    return hits;
}

static float dist_xy(to_xy_t b, to_xy_t a){
    float dx=b.x-a.x;
    float dy=b.y-a.y;

    return sqrtf((dx*dx)+(dy*dy));
}



track_t track_update(detection_t detection_array[],uint8_t sus_objects){
    switch (target.target_state) {
        case STATE_SURVEY:
        for(uint8_t i=0;i<sus_objects;i++){
            if(detection_array[i].width>=PERSON_MIN_WIDTH_CM && detection_array[i].width<=PERSON_MAX_WIDTH_CM){
                to_xy_t point;
                point=convert_xy(detection_array[i].bearing, detection_array[i].distance);

                if (dist_xy(point,rejected_spot) < CONFIRM_MIN_MOVE_CM) {
                    continue;
                }

                target.first_seen.x=point.x;
                target.first_seen.y=point.y;

                target.position.x=point.x;
                target.position.y=point.y;

                target.seen_at_ms=detection_array[i].time_stamp_ms;
                target.first_seen_ms=detection_array[i].time_stamp_ms;

                target.look_history=0;
                target.look_count=0;
                target.max_disp=0;
                target.miss_count=0;

                target.target_state=STATE_CONFIRMING;

                

                break;

            }
        }
        
        break;
    case STATE_CONFIRMING: {
    to_xy_t point;
    int8_t best_index=-1;
    float best_dist=FLT_MAX;
    
    for(uint8_t i=0;i<sus_objects;i++){
    if(detection_array[i].width>=MATCH_MIN_WIDTH_CM && detection_array[i].width<=MATCH_MAX_WIDTH_CM){
        float dist=0;
    point=convert_xy(detection_array[i].bearing, detection_array[i].distance);

    

    dist=dist_xy(point, target.position);
        if(dist<best_dist){
            best_dist=dist;
            best_index=i;
        }
    }
    }

    if(best_index!=-1 && best_dist<=CONFIRM_GATE_CM){
        point=convert_xy(detection_array[best_index].bearing, detection_array[best_index].distance);
           
        target.vx=(point.x-target.position.x)/((detection_array[best_index].time_stamp_ms-target.seen_at_ms)/1000.0f);
        target.vy=(point.y-target.position.y)/((detection_array[best_index].time_stamp_ms-target.seen_at_ms)/1000.0f);

        target.position.x=point.x;
        target.position.y=point.y;

        if((dist_xy(point, target.first_seen))>target.max_disp){
            target.max_disp=dist_xy(point,target.first_seen);
        }

        target.seen_at_ms=detection_array[best_index].time_stamp_ms;

        
        push_look(true);
        target.miss_count=0;
        
        


    }
    else {
        push_look(false);
        target.miss_count++;
    }

    if(target.look_count<4){
        target.look_count++;
    }
   


    if(count_hits()>=3&&target.max_disp>=CONFIRM_MIN_MOVE_CM){
        target.target_state=STATE_TRACKING;
        target.miss_count=0;
    }
    else if(count_hits()>=3 && ((target.seen_at_ms-target.first_seen_ms)/1000.0f)>=CONFIRM_STATUE_S){
        target.target_state=STATE_SURVEY;
        rejected_spot.x=target.position.x;
        rejected_spot.y=target.position.y;
    }

    if(target.look_count-count_hits()>=2){
        target.target_state=STATE_SURVEY;
    }
    

    break;
    }
    case STATE_TRACKING:
    {
    to_xy_t point;
    int8_t best_index=-1;
    float best_dist=FLT_MAX;


        for(uint8_t i=0;i<sus_objects;i++){
    if(detection_array[i].width>=MATCH_MIN_WIDTH_CM && detection_array[i].width<=MATCH_MAX_WIDTH_CM){
    float dist=0;
    float dt;
    to_xy_t predicted;
    point=convert_xy(detection_array[i].bearing, detection_array[i].distance);

    dt=(detection_array[i].time_stamp_ms-target.seen_at_ms)/1000.0f;

    predicted.x=target.position.x+target.vx*dt;
    predicted.y=target.position.y+target.vy*dt;
    

    dist=fminf(dist_xy(point,predicted),dist_xy(point,target.position));
        if(dist<best_dist){
            best_dist=dist;
            best_index=i;
        }
    }
    }
    float dt=0;
    float gate=0;
    if(best_index!=-1){
        dt=(detection_array[best_index].time_stamp_ms-target.seen_at_ms)/1000.0f;
        gate=TRACK_GATE_BASE_CM+TRACK_GATE_GROWTH_CM_S*dt;
    }
    if(best_index!=-1 && best_dist<=gate){
        point=convert_xy(detection_array[best_index].bearing, detection_array[best_index].distance);
           
        target.vx=(point.x-target.position.x)/((detection_array[best_index].time_stamp_ms-target.seen_at_ms)/1000.0f);
        target.vy=(point.y-target.position.y)/((detection_array[best_index].time_stamp_ms-target.seen_at_ms)/1000.0f);

        target.position.x=point.x;
        target.position.y=point.y;

        target.seen_at_ms=detection_array[best_index].time_stamp_ms;
        target.miss_count=0;
    }
    else{
        target.miss_count++;
        if(target.miss_count>=TRACK_MAX_MISSES){
            target.target_state=STATE_SURVEY;
        }
    }
    break; 
    }
}
    return target;
}
