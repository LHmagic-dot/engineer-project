/* Full firmware path with only the peripherals and unrelated subsystems mocked.
 * Real OPS parser + DMA service + SLCAN + CAN queue and emergency stop. */
#define TEST_OPS_PIPELINE
#include "test_nav_can.c"
#include "test_ops_port.c"

static const char vector[]=
    "T000001007F60000140A006B\rT000002007F60000140A006B\r"
    "T000003007F60100140A006B\rT000004007F60100140A006B\r";

static int drive_then_trip(unsigned cause) {
    tick=UINT32_MAX-3600u; sent=0; seq=65513u;
    mock_rpm=0; corrupt_frame=false;
    OpsPort_Init(); CanBridge_Init(); Slcan_Init();
    command("L?\r");check(!strcmp(reply,"LOPS2G\r"));
    command("O\r");check(CanBridge_IsOpen());
    for(unsigned i=0;i<36;i++){feed(4); command("P?\r"); CanBridge_Service();}
    check(state.view.learning==2 && !OpsPort_DriveReady(tick));
    command(vector);CanBridge_Service();check(!sent && strstr(reply,"W,OPS"));
    command("P20001\r");check(!strncmp(reply,"OP2,0001,",9) && OpsPort_DriveReady(tick));
    command(vector);CanBridge_Service();check(sent==4 && !CanBridge_OpsTrip());
    mock_rpm=20;
    for(unsigned i=0;i<12;i++){
        char request[16];
        feed(4);
        snprintf(request,sizeof request,"P2%04X\r",i+2);
        command(request);
        command(vector);CanBridge_Service();
        check(sent==8+4*i && !CanBridge_OpsTrip());
    }
    check(!state.view.learning && state.view.calibrated);
    unsigned before=sent;
    command(vector); /* staged, not submitted */
    switch(cause){
        case 0: corrupt_frame=true;feed(4);break;
        case 1: seq++;feed(4);break;
        case 2: dma.LISR=0x200;OpsPort_Service();dma.LISR=0;break;
        case 3: /* P? does not renew. Actual OPS and CAN traffic continue. */
            feed(4);command("P?\r");feed(4);command("P?\r");
            for(int i=0;i<3;i++){tick+=10;OpsPort_Service();}
            break;
        case 4: /* one wheel stops reporting */
            feed(3);command("P2000F\r");feed(3);command("P20010\r");
            for(int i=0;i<4;i++){tick+=10;OpsPort_Service();}
            break;
        case 5: /* transport backpressure */
            blocked=true;feed(4);command("P2000F\r");feed(4);command("P20010\r");
            blocked=false;
            for(int i=0;i<3;i++){tick+=10;OpsPort_Service();}
            break;
        case 6: /* sensor silent while PC keeps requesting */
            for(int i=1;i<=23;i++){
                tick+=10;OpsPort_Service();
                if(i==10||i==20)command("P20020\r");
            }
            break;
        default:return 1;
    }
    CanBridge_Service();check(CanBridge_OpsTrip() && CanBridge_WheelTimeoutMask()==0x1e);
    check(sent==before+4);
    for(unsigned i=0;i<4;i++)
        check(sent_frames[before+i].id==((i+1)<<8) && sent_frames[before+i].data[0]==0xfe);
    command("");check(strstr(reply,"W,OPS_LOCK"));
    corrupt_frame=false;mock_rpm=0;
    for(int i=0;i<40;i++){feed(4);command("P20023\r");CanBridge_Service();}
    command(vector);CanBridge_Service();check(sent==before+4 && CanBridge_OpsTrip());
    advance_tick=true;command("C\rS6\rO\r");advance_tick=false;
    check(!CanBridge_OpsTrip() && !OpsPort_DriveReady(tick));
    check(!state.view.learning);
    return 0;
}
int main(void){
    for(unsigned cause=0;cause<7;cause++)check(!drive_then_trip(cause));
    puts("PASS DMA/OPS/OP2/SLCAN/CAN: seven injected faults, 4 FE, stale queue discarded, reconnect cold");
    return 0;
}
