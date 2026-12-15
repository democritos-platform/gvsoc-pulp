#ifndef __PCM_HPP__
#define __PCM_HPP__

#include <vp/vp.hpp>
#include <vp/itf/io.hpp>
#include <algorithm>
#include <stdio.h>
#include <pthread.h>
#include <random>
#include <vector>

#include <pcm_hwpe_archi.hpp>

// User Registers addresses
#define STATUS_REGISTER 0x41000
#define CMD_REGISTER    0x41004

// User Commands
#define COMPUTE_CMD     0x0
#define PARAMETER_CMD   0x1
#define ABORT_CMD       0x4

typedef uint64_t strobe_t;

// MVM threading configuration
#define NUM_THREADS 4

// PCM design parameters
#define PCM_NUM_LAYERS 8

// Structure to pass data to pthread worker threads
struct MvmThreadData {
    int32_t* full_prec_res;
    const int8_t* Xi_buf;
    const int8_t* weights;
    uint32_t j;
    uint32_t sec;
    bool sec_reuse;
    uint16_t sec_mask;
    bool la_active;
    uint8_t sec_rep;
    uint32_t layer;
    uint32_t start_i;
    uint32_t end_i;
};

class Pcm_HWPE;

enum pcm_hwpe_state_t {
    IDLE,
    WRITE_RF,
    CONFIG,
    STREAMIN,
    EXEC_JOB,
    STREAMOUT,
    FINISHED
};

// Snapshot of one queued job's config-register block (offsets
// PCM_HWPE_JOB_REG_OFFS..PCM_HWPE_EN_CASTING, N_CFG_REGS words). It exists 
// solely so commit()/start_next_job() can stage/materialize a job's parameters
// into/out of register_file without letting the next job's writes clobber an
//  already-committed-but-not-yet-dispatched one.
struct PcmJob {
    uint32_t regs[N_CFG_REGS];
    PcmJob() { for (uint32_t i = 0; i < N_CFG_REGS; i++) regs[i] = 0; }
};

class Pcm_HWPE_Engine {
    public:
        Pcm_HWPE_Engine(Pcm_HWPE* pcm);
        Pcm_HWPE_Engine();
        void compute_mvm(Pcm_HWPE* pcm, uint16_t sec_mask, bool sec_reuse, uint8_t sec_rep);
        int8_t Xi_buf[512];
        int handle_config(
            Pcm_HWPE    *pcm,
            uint32_t    ext_ctrl_addr,
            uint32_t    *ext_ctrl,
            bool        ext_write_ctrl
        );
        vp::IoReqStatus handle_compute(
            Pcm_HWPE        *pcm,
            uint8_t         ext_addr,
            bool            ext_write,
            bool            ext_data_in_shift,
            uint64_t        ext_data_in,
            uint64_t        ext_data_out,
            int             *latency
        );

    private:
        Pcm_HWPE*       pcm                 ;
        uint32_t        ext_ctrl_addr       ;
        uint32_t        *ext_ctrl           ;
        bool            ext_write_ctrl      ;
        uint32_t        ext_addr            ;
        bool            ext_write           ;
        bool            ext_data_in_shift   ;
        uint64_t        ext_data_in         ;
        uint64_t        ext_data_out        ;
        uint32_t        user_registers[2]   ;
        int8_t          Xi[512]             ;
        int8_t          weights[8*512*512]  ;
        int16_t         Yi[512]             ; // MVM outputs requantized to out_bits, stored as int16
        uint32_t        mvm_latency         ;
        double          requant_scale       ;
        int32_t         out_min             ;
        int32_t         out_max             ;
        uint8_t         local_array[4]      ; // Active local arrays, set by handle_compute()

        // Gaussian noise of the MVM, sigmas set by pcm.py (0 disables a term)
        double              readout_noise_sigma_lsb ; // Per output and MVM, in LSB of the output
        double              cell_read_noise_sigma   ; // Per cell and MVM, in weight units
        std::vector<float>  programming_error       ; // Fixed error of each cell, in weight units, empty when disabled
        std::mt19937_64     mvm_noise_generator     ;
        std::normal_distribution<double> unit_normal;

        void init_noise();
        void add_noise(double *noisy_full_prec_res, const uint8_t *sectors, uint8_t active_sectors, uint32_t layer,
            uint16_t sec_mask, bool sec_reuse, uint8_t sec_rep);

        int stream_out_results();
};

class Pcm_HWPE_Streamer {
    public:
        Pcm_HWPE_Streamer(Pcm_HWPE* pcm, bool is_write);
        Pcm_HWPE_Streamer();
        int iterate(void* buf, strobe_t strb);
        void configure(
                uint32_t base_addr  ,
                uint32_t tot_len    ,
                uint32_t d0_len     ,
                uint32_t d0_stride  ,
                uint32_t d1_len     ,
                uint32_t d1_stride  ,
                uint32_t d2_len     ,
                uint32_t d2_stride  ,
                uint32_t d3_stride  
        );
        void set_base_addr(uint32_t addr);
        uint32_t get_base_addr();
        bool is_done();
        int rw_data(int width, void* buf, strobe_t strb);

    private:
        Pcm_HWPE*   pcm         ;
        vp::IoReq*  req         ;

        uint32_t    pos         ;
        uint32_t    tot_iters   ;
        uint32_t    d0_iters    ;
        uint32_t    d1_iters    ;
        uint32_t    d2_iters    ;

        uint32_t    base_addr   ;
        uint32_t    tot_len     ;
        uint32_t    d0_len      ;
        uint32_t    d0_stride   ;
        uint32_t    d1_len      ;
        uint32_t    d1_stride   ;
        uint32_t    d2_len      ;
        uint32_t    d2_stride   ;
        uint32_t    d3_stride   ;
        bool        is_write    ;
};

class Pcm_HWPE_Controller {
    public:
        Pcm_HWPE_Controller(Pcm_HWPE* pcm);
    private:
        Pcm_HWPE*           pcm     ;
        pcm_hwpe_state_t    state   ;
};

class Pcm_HWPE : public vp::Component
{

public:
    Pcm_HWPE(vp::ComponentConf &config);

    void reset(bool active);

    // HWPE RF
    uint32_t register_file[56];

    // Streamer master port
    vp::IoMaster stream_mst;

    // HWPE slave port
    vp::IoSlave hwpe_slv;

    // Streamers
    Pcm_HWPE_Streamer inp_stream;
    Pcm_HWPE_Streamer out_stream;

    // Traces
    vp::Trace trace;

    // Internal state
    vp::reg_32 state;

    // Done irq line (to the tile Event Unit). Same scheme as light_redmule / Magia iDMA and FSync
    // ctrls: 1-cycle pulse, sync(true) on job completion and sync(false) on the next cycle.
    // No sync(false) elsewhere (reset, job start): the Event Unit latches an event on any sync,
    // whatever the value, so a standalone deassert would raise a spurious PCM event.
    vp::WireMaster<bool> done;

    // Currently dispatched job's snapshot (populated by start_next_job()),
    // read directly by the engine/streamer datapath in place of
    // register_file for job-scoped registers (see PCM_JOB_REG_IDX)
    PcmJob job;

private:
    static vp::IoReqStatus hwpe_slave(vp::Block *__this, vp::IoReq *req);

    static void fsm_start_handler(vp::Block *__this, vp::ClockEvent *event);
    static void fsm_handler(vp::Block *__this, vp::ClockEvent *event);
    static void fsm_end_handler(vp::Block *__this, vp::ClockEvent *event);
    static void done_clear_handler(vp::Block *__this, vp::ClockEvent *event);

    void fsm_loop();
    int fsm();

    Pcm_HWPE_Engine engine;

    vp::ClockEvent *fsm_start_event;
    vp::ClockEvent *fsm_event;
    vp::ClockEvent *fsm_end_event;
    vp::ClockEvent *done_clear_event;   // deasserts the done irq 1 cycle after completion

    // Job queue (ACQUIRE/TRIGGER/SOFT_CLEAR protocol, depth
    // PCM_HWPE_N_CONTEXT). Job-config register writes redirect straight
    // into contexts[cxt_cfg_ptr] (see hwpe_slave()), never into the flat
    // register_file.
    PcmJob   contexts[PCM_HWPE_N_CONTEXT];
    uint8_t  job_id_counter;
    int      job_state;                    // 0 = free, -2 = acquired-not-committed
    int      job_pending;                  // 0..PCM_HWPE_N_CONTEXT
    int      cxt_cfg_ptr;
    int      cxt_use_ptr;
    int32_t  cxt_job_id[PCM_HWPE_N_CONTEXT];
    int32_t  running_job_id;

    int32_t acquire();
    void    commit(bool start);
    void    start_next_job();
    void    soft_clear();
};

#endif