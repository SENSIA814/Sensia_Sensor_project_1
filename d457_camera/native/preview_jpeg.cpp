// Isolated S600 JPU encoder. Private bounded NV12 -> JPEG pipe protocol.
// Vendor SDK logging is redirected away from the binary output descriptor.
#include <hb_media_codec.h>
#include <unistd.h>
#include <signal.h>
#include <sys/prctl.h>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

static bool transfer(int fd, void* data, size_t size, bool writing) {
    auto* p = static_cast<uint8_t*>(data);
    while (size) {
        ssize_t n = writing ? write(fd, p, size) : read(fd, p, size);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return false;
        p += n; size -= static_cast<size_t>(n);
    }
    return true;
}

static bool reply(int fd, int32_t status, uint32_t size, uint32_t micros, void* data=nullptr) {
    uint32_t header[4] = {0x3155504a, static_cast<uint32_t>(status), size, micros}; // JPU1, little endian
    return transfer(fd, header, sizeof(header), true) && (!size || transfer(fd, data, size, true));
}

int main(int argc, char** argv) {
    if (argc != 4) return 2;
    const int w=std::atoi(argv[1]), h=std::atoi(argv[2]), quality=std::atoi(argv[3]);
    if (w<16 || h<16 || w>4096 || h>2160 || w%16 || h%2 || quality<1 || quality>100) return 2;
    int wire=dup(STDOUT_FILENO);
    if (wire<0 || dup2(STDERR_FILENO,STDOUT_FILENO)<0) return 3;
    setvbuf(stdout,nullptr,_IONBF,0);
    signal(SIGPIPE,SIG_IGN);
    prctl(PR_SET_PDEATHSIG,SIGTERM);
    media_codec_context_t context{};
    context.encoder=true;
    context.codec_id=MEDIA_CODEC_ID_JPEG;
    auto& p=context.video_enc_params;
    p.width=w; p.height=h; p.pix_fmt=MC_PIXEL_FORMAT_NV12;
    p.bitstream_buf_size=(w*h*3/2+4095)&~4095;
    p.frame_buf_count=3; p.bitstream_buf_count=3; p.external_frame_buf=false;
    p.gop_params.gop_preset_idx=1; p.rot_degree=MC_CCW_0; p.mir_direction=MC_DIRECTION_NONE;
    p.enable_user_pts=1; p.jpeg_enc_config.quality_factor=quality;
    p.mjpeg_enc_config.restart_interval=w/16;
    bool initialized=false, started=false;
    int result=hb_mm_mc_initialize(&context);
    if (!result) { initialized=true; result=hb_mm_mc_configure(&context); }
    mc_av_codec_startup_params_t startup{};
    if (!result) { result=hb_mm_mc_start(&context,&startup); started=!result; }
    if (!reply(wire,result,0,0)) result=-1;
    const uint32_t input_size=static_cast<uint32_t>(w*h*3/2);
    std::vector<uint8_t> raw(input_size);
    while (!result) {
        uint32_t header[2];
        if (!transfer(STDIN_FILENO,header,sizeof(header),false)) break;
        if (header[0]!=0x3231564e || header[1]!=input_size) { result=-1001; reply(wire,result,0,0); break; }
        if (!transfer(STDIN_FILENO,raw.data(),raw.size(),false)) break;
        auto begin=std::chrono::steady_clock::now();
        media_codec_buffer_t input{},output{};
        media_codec_output_buffer_info_t info{};
        result=hb_mm_mc_dequeue_input_buffer(&context,&input,500);
        if (result) { reply(wire,result,0,0); break; }
        input.type=MC_VIDEO_FRAME_BUFFER;
        input.vframe_buf.width=w; input.vframe_buf.height=h;
        input.vframe_buf.pix_fmt=MC_PIXEL_FORMAT_NV12; input.vframe_buf.size=input_size;
        // Supported preview widths are aligned; planes are supplied by the SDK.
        const auto& frame=input.vframe_buf;
        if (!frame.vir_ptr[0] || !frame.vir_ptr[1]
            || (frame.stride && frame.stride!=w) || (frame.vstride && frame.vstride!=w)
            || (frame.compSize[0] && frame.compSize[0]<static_cast<unsigned>(w*h))
            || (frame.compSize[1] && frame.compSize[1]<static_cast<unsigned>(w*h/2))) {
            result=-1002; reply(wire,result,0,0); break;
        }
        std::memcpy(input.vframe_buf.vir_ptr[0],raw.data(),w*h);
        std::memcpy(input.vframe_buf.vir_ptr[1],raw.data()+w*h,w*h/2);
        result=hb_mm_mc_queue_input_buffer(&context,&input,500);
        if (!result) result=hb_mm_mc_dequeue_output_buffer(&context,&output,&info,500);
        if (result) { reply(wire,result,0,0); break; }
        uint32_t size=output.vstream_buf.size;
        auto* bytes=output.vstream_buf.vir_ptr;
        // This SDK reports aligned storage size, including zero padding after EOI.
        if (bytes && size<=static_cast<uint32_t>(p.bitstream_buf_size))
            while (size>2 && bytes[size-1]==0) --size;
        auto micros=std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-begin).count();
        bool valid=bytes && size>=4 && size<=static_cast<uint32_t>(p.bitstream_buf_size)
            && bytes[0]==0xff && bytes[1]==0xd8 && bytes[size-2]==0xff && bytes[size-1]==0xd9;
        if (!valid) std::fprintf(stderr,"Invalid JPEG output size=%u limit=%d\n",size,p.bitstream_buf_size);
        bool sent=valid ? reply(wire,0,size,static_cast<uint32_t>(micros),bytes) : reply(wire,-1003,0,0);
        int release=hb_mm_mc_queue_output_buffer(&context,&output,500);
        if (!sent || !valid || release) { result=release ? release : -1003; break; }
    }
    if (started) hb_mm_mc_pause(&context);
    if (initialized) hb_mm_mc_release(&context);
    close(wire);
    return result ? 1 : 0;
}
