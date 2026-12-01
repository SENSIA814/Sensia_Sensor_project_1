// Isolated S600 VPU: bounded NV12 input -> one low-delay H264/H265 access unit.
#include <hb_media_codec.h>
#include <unistd.h>
#include <signal.h>
#include <sys/prctl.h>
#include <chrono>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
static bool transfer(int fd,void* data,size_t size,bool writing) {
    auto* p=static_cast<unsigned char*>(data);
    while(size){ssize_t n=writing?write(fd,p,size):read(fd,p,size);if(n<0&&errno==EINTR)continue;if(n<=0)return false;p+=n;size-=n;}return true;
}
static bool reply(int fd,int status,uint32_t size,uint32_t micros,uint32_t flags,void* data=nullptr) {
    uint32_t h[]={0x31555056,uint32_t(status),size,micros,flags};
    return transfer(fd,h,sizeof(h),true)&&(!size||transfer(fd,data,size,true));
}
static bool keyframe(const uint8_t* data,size_t size,bool hevc) {
    for(size_t i=0;i+4<size;++i)if(data[i]==0&&data[i+1]==0) {
        size_t n=data[i+2]==1?i+3:(data[i+2]==0&&data[i+3]==1?i+4:size);
        if(n>=size)continue;
        int type=hevc?(data[n]>>1)&63:data[n]&31;
        if(hevc?(type>=16&&type<=21):type==5)return true;
    }return false;
}
int main(int argc,char** argv) {
    if(argc!=6)return 2;
    int w=atoi(argv[1]),h=atoi(argv[2]),fps=atoi(argv[4]),qp=atoi(argv[5]);bool hevc=!strcmp(argv[3],"h265");
    if((!hevc&&strcmp(argv[3],"h264"))||w<64||h<64||w>4096||h>2160||w%16||h%2||fps<1||fps>60||qp<10||qp>45)return 2;
    int wire=dup(1);if(wire<0||dup2(2,1)<0)return 3;setvbuf(stdout,nullptr,_IONBF,0);
    signal(SIGPIPE,SIG_IGN);prctl(PR_SET_PDEATHSIG,SIGTERM);
    media_codec_context_t context{};context.encoder=true;context.codec_id=hevc?MEDIA_CODEC_ID_H265:MEDIA_CODEC_ID_H264;
    auto& p=context.video_enc_params;p.width=w;p.height=h;p.pix_fmt=MC_PIXEL_FORMAT_NV12;
    p.bitstream_buf_size=(w*h*3/2+65536+4095)&~4095;p.frame_buf_count=3;p.bitstream_buf_count=3;p.external_frame_buf=false;
    p.gop_params.gop_preset_idx=2; // IPPP, no B frames or display reordering.
    p.gop_params.decoding_refresh_type=2;p.rot_degree=MC_CCW_0;p.mir_direction=MC_DIRECTION_NONE;p.enable_user_pts=1;
    if(hevc){p.rc_params.mode=MC_AV_RC_MODE_H265FIXQP;auto& q=p.rc_params.h265_fixqp_params;
        q.intra_period=4;q.frame_rate=fps;q.force_qp_I=qp;q.force_qp_P=qp;q.force_qp_B=qp;
    }else{p.rc_params.mode=MC_AV_RC_MODE_H264FIXQP;auto& q=p.rc_params.h264_fixqp_params;
        q.intra_period=4;q.frame_rate=fps;q.force_qp_I=qp;q.force_qp_P=qp;q.force_qp_B=qp;
        p.h264_enc_config.h264_profile=MC_H264_PROFILE_MP;p.h264_enc_config.h264_level=MC_H264_LEVEL4;
    }
    bool initialized=false,started=false;int result=hb_mm_mc_initialize(&context);
    if(!result){initialized=true;result=hb_mm_mc_set_explicit_header_config(&context,1);}
    // OpenCV I420 input is BT.601 limited range; advertise that in the stream.
    mc_video_vui_params_t vui{};
    if(!result)result=hb_mm_mc_get_vui_config(&context,&vui);
    if(!result){
        if(hevc){auto& v=vui.h265_vui;v.video_signal_type_present_flag=1;v.video_format=5;
            v.video_full_range_flag=0;v.colour_description_present_flag=1;
            v.colour_primaries=6;v.transfer_characteristics=6;v.matrix_coefficients=6;
        }else{auto& v=vui.h264_vui;v.video_signal_type_present_flag=1;v.video_format=5;
            v.video_full_range_flag=0;v.colour_description_present_flag=1;
            v.colour_primaries=6;v.transfer_characteristics=6;v.matrix_coefficients=6;}
        result=hb_mm_mc_set_vui_config(&context,&vui);
    }
    if(!result)result=hb_mm_mc_configure(&context);
    mc_av_codec_startup_params_t startup{};
    if(!result){result=hb_mm_mc_start(&context,&startup);started=!result;}
    if(!reply(wire,result,0,0,0))result=-1;
    uint32_t frame_size=w*h*3/2;std::vector<uint8_t> frame(frame_size);uint64_t seq=0;
    while(!result){
        uint32_t head[3];if(!transfer(0,head,sizeof(head),false))break;
        if(head[0]!=0x3231564e||head[1]!=frame_size||head[2]>1){result=-2001;reply(wire,result,0,0,0);break;}
        if(!transfer(0,frame.data(),frame.size(),false))break;
        auto begin=std::chrono::steady_clock::now();
        if(head[2]){result=hb_mm_mc_request_idr_frame(&context);if(!result)result=hb_mm_mc_request_idr_header(&context,1);}
        media_codec_buffer_t in{},out{};media_codec_output_buffer_info_t info{};
        if(!result)result=hb_mm_mc_dequeue_input_buffer(&context,&in,500);
        if(result){reply(wire,result,0,0,0);break;}
        auto& f=in.vframe_buf;
        int stride=f.stride?f.stride:w,uv_stride=f.vstride?f.vstride:stride;
        if(!f.vir_ptr[0]||!f.vir_ptr[1]||stride<w||uv_stride<w||
           (f.compSize[0]&&f.compSize[0]<uint32_t(stride*h))||(f.compSize[1]&&f.compSize[1]<uint32_t(uv_stride*h/2))){
            result=-2002;reply(wire,result,0,0,0);break;}
        for(int y=0;y<h;++y)memcpy(f.vir_ptr[0]+y*stride,frame.data()+y*w,w);
        for(int y=0;y<h/2;++y)memcpy(f.vir_ptr[1]+y*uv_stride,frame.data()+w*h+y*w,w);
        in.type=MC_VIDEO_FRAME_BUFFER;f.width=w;f.height=h;f.pix_fmt=MC_PIXEL_FORMAT_NV12;f.size=frame_size;f.pts=++seq;
        result=hb_mm_mc_queue_input_buffer(&context,&in,500);
        if(!result)result=hb_mm_mc_dequeue_output_buffer(&context,&out,&info,500);
        if(result){reply(wire,result,0,0,0);break;}
        auto& stream=out.vstream_buf;bool valid=stream.vir_ptr&&stream.size>4&&stream.size<=uint32_t(p.bitstream_buf_size);
        uint32_t micros=std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-begin).count();
        bool sent=valid?reply(wire,0,stream.size,micros,keyframe(stream.vir_ptr,stream.size,hevc),stream.vir_ptr):reply(wire,-2003,0,0,0);
        int release=hb_mm_mc_queue_output_buffer(&context,&out,500);
        if(!sent||!valid||release){result=release?release:-2003;break;}
    }
    if(started)hb_mm_mc_pause(&context);if(initialized)hb_mm_mc_release(&context);close(wire);return result?1:0;
}
