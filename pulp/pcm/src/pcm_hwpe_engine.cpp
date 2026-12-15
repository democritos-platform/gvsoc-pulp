#include <fstream>
#include <sstream>
#include <cstdint>
#include <cmath>
#include <pcm.hpp>

// Helper function for selecting the right sector when reusing matrix weights
uint8_t input_sec_sel(uint16_t sec_mask, bool sec_reuse, uint8_t sec_rep, uint8_t sec) {
    switch (sec_mask)
    {
    case 0x0001:
        return sec_rep;
    case 0x0010:
        return sec_rep;
    case 0x0100:
        return sec_rep;
    case 0x1000:
        return sec_rep;
    case 0x0011:
        if (sec_reuse) {
            return sec + 2;
        } else {
            return sec;
        }
    case 0x1100:
        if (sec_reuse) {
            return sec + 2;
        } else {
            return sec;
        }
    case 0x0111:
        return sec;
    case 0x1110:
        return sec;
    default:
        return sec;
    }
}

uint8_t weight_sec_sel(uint16_t sec_mask, bool sec_reuse, uint8_t sec_rep, uint8_t sec) {
    switch (sec_mask)
    {
    case 0x0001:
        return 0;
    case 0x0010:
        return 1;
    case 0x0100:
        return 2;
    case 0x1000:
        return 3;
    case 0x0011:
        return sec;
    case 0x1100:
        return sec + 2;
    case 0x0111:
        return sec;
    case 0x1110:
        return sec + 1;
    default:
        return sec;
    }
}

// Thread worker function for computing MVM innermost loop
void* mvm_thread_worker(void* arg) {
    MvmThreadData* data = (MvmThreadData*)arg;

    uint8_t inp_sec, weight_sec;

    inp_sec = input_sec_sel(data->sec_mask, data->sec_reuse, data->sec_rep, data->sec);
    weight_sec = weight_sec_sel(data->sec_mask, data->sec_reuse, data->sec_rep, data->sec);
    
    for (uint32_t i = data->start_i; i < data->end_i; i++) {
        if (data->la_active)
            data->full_prec_res[i] += (int32_t)data->Xi_buf[data->j + inp_sec * 128] * 
                                  (int32_t)data->weights[512 * 512 * data->layer + i + 512 * (data->j + weight_sec * 128)];
    }
    
    pthread_exit(NULL);
}

Pcm_HWPE_Engine::Pcm_HWPE_Engine(Pcm_HWPE* pcm){
    this->pcm = pcm;

    this->ext_ctrl_addr = 0;
    this->ext_ctrl = NULL;
    this->ext_write_ctrl = false;
    this->ext_addr = 0;
    this->ext_write = false;
    this->ext_data_in_shift = false;
    this->ext_data_in = 0;
    this->ext_data_out = 0;
    this->mvm_latency = this->pcm->get_js_config()->get_child_int("mvm_latency");

    // Requantization of the MVM results (out_bits and requant_scale set by pcm.py)
    int out_bits = this->pcm->get_js_config()->get_child_int("out_bits");
    this->requant_scale = this->pcm->get_js_config()->get("requant_scale")->get_double();
    this->out_min = -(1 << (out_bits - 1));
    this->out_max = (1 << (out_bits - 1)) - 1;

    for(uint32_t i=0; i<512; i++)
        this->Xi_buf[i] = 0;

    this->init_noise();
}

Pcm_HWPE_Engine::Pcm_HWPE_Engine() {
	this->pcm = (Pcm_HWPE *) NULL;
}

// Read the noise sigmas and draw the programming error of every cell.
void Pcm_HWPE_Engine::init_noise() {
    js::Config *config = this->pcm->get_js_config();
    uint32_t noise_seed = config->get("noise_seed")->get_int();
    uint32_t noise_stream_index = config->get("noise_stream")->get_int();

    this->readout_noise_sigma_lsb = config->get("readout_noise_sigma_lsb")->get_double();
    this->cell_read_noise_sigma = config->get("cell_read_noise_sigma_weight")->get_double();

    std::seed_seq mvm_noise_seed{noise_seed, noise_stream_index, 0u};
    this->mvm_noise_generator.seed(mvm_noise_seed);

    double programming_error_sigma = config->get("programming_error_sigma_weight")->get_double();
    if (programming_error_sigma > 0) {
        // Separate generator: the per-MVM noise does not depend on the programming error being enabled
        std::seed_seq programming_error_seed{noise_seed, noise_stream_index, 1u};
        std::mt19937_64 programming_error_generator(programming_error_seed);
        std::normal_distribution<float> programming_error_distribution(0, programming_error_sigma);

        this->programming_error.resize(PCM_NUM_LAYERS * 512 * 512);
        for (float &cell_error : this->programming_error)
            cell_error = programming_error_distribution(programming_error_generator);
    }
}

// Add the noise of one MVM to the full precision results. Sectors and local arrays are selected as in the MVM.
void Pcm_HWPE_Engine::add_noise(double *noisy_full_prec_res, const uint8_t *sectors, uint8_t active_sectors, uint32_t layer,
    uint16_t sec_mask, bool sec_reuse, uint8_t sec_rep)
{
    double input_square_sum[4] = {0, 0, 0, 0}; // Per local array, over the inputs it is driven with

    for (uint32_t sec=0; sec<active_sectors; sec++) {
        uint8_t weight_sec = weight_sec_sel(sec_mask, sec_reuse, sec_rep, sec);
        const int8_t *sec_inputs = this->Xi_buf + input_sec_sel(sec_mask, sec_reuse, sec_rep, sec) * 128;
        uint8_t active_local_arrays = sectors[sec] != 0 ? sectors[sec] : sectors[weight_sec];

        for (uint32_t local_array=0; local_array<4; local_array++) {
            if (!(active_local_arrays & (1 << local_array)))
                continue;

            for (uint32_t j=0; j<128; j++) {
                input_square_sum[local_array] += (double)sec_inputs[j] * sec_inputs[j];

                if (!this->programming_error.empty()) {
                    const float *row_programming_error = &this->programming_error[512 * 512 * layer + 512 * (j + weight_sec * 128)];
                    for (uint32_t i=local_array*128; i<(local_array+1)*128; i++)
                        noisy_full_prec_res[i] += (double)sec_inputs[j] * row_programming_error[i];
                }
            }
        }
    }

    if (this->readout_noise_sigma_lsb > 0 || this->cell_read_noise_sigma > 0) {
        double readout_noise_sigma_full_prec = this->readout_noise_sigma_lsb / this->requant_scale;

        // The independent read noises of the cells of a column add up to one Gaussian
        for (uint32_t i=0; i<512; i++) {
            double cell_read_noise_variance = this->cell_read_noise_sigma * this->cell_read_noise_sigma * input_square_sum[i / 128];
            double column_noise_sigma = std::sqrt(readout_noise_sigma_full_prec * readout_noise_sigma_full_prec + cell_read_noise_variance);
            noisy_full_prec_res[i] += column_noise_sigma * this->unit_normal(this->mvm_noise_generator);
        }
    }
}

void Pcm_HWPE_Engine::compute_mvm(Pcm_HWPE *pcm, uint16_t sec_mask, bool sec_reuse, uint8_t sec_rep) {
    this->pcm = pcm;

    int32_t full_prec_res[512];
    uint8_t layer;
    uint8_t sectors[4] = {0, 0, 0, 0};
    uint8_t active_sectors = 0;
    uint8_t local_array[4] = {0, 0, 0, 0};
    
    // Initialize accumulators
    for (uint32_t i=0; i<512; i++){
        std::fill(full_prec_res, full_prec_res+512, 0);
    }

    // Detect active sectors
    sectors[0] = (this->pcm->job.regs[PCM_JOB_REG_IDX(PCM_HWPE_ACT_SECT_0)]) & 0x0F;
    sectors[1] = (this->pcm->job.regs[PCM_JOB_REG_IDX(PCM_HWPE_ACT_SECT_1)]) & 0x0F;
    sectors[2] = (this->pcm->job.regs[PCM_JOB_REG_IDX(PCM_HWPE_ACT_SECT_2)]) & 0x0F;
    sectors[3] = (this->pcm->job.regs[PCM_JOB_REG_IDX(PCM_HWPE_ACT_SECT_3)]) & 0x0F;

    for (uint32_t sec=0; sec<4; sec++){
        pcm->trace.msg(vp::TraceLevel::DEBUG, "sector[%d] = %x\n", sec, sectors[sec]);
        if (sectors[sec] != 0) {
            active_sectors++;
        }
    }

    // Detect active layer
    layer = this->pcm->job.regs[PCM_JOB_REG_IDX(PCM_HWPE_ACT_LAYER)] & 0xFF;

    // Compute MVM - only signed MVM implemented
    for (uint32_t sec=0; sec<active_sectors; sec++) {
        // Detect active local array
        for (uint32_t la=0; la<4; la++) {
            if (sectors[sec] != 0) {
                local_array[la] = sectors[sec] & (1 << la);
            } else {
                local_array[la] = sectors[weight_sec_sel(sec_mask, sec_reuse, sec_rep, sec)] & (1 << la);
            }
        }

        for (uint32_t j=0; j<128; j++){
            // Parallelize the innermost loop with pthreads
            pthread_t threads[NUM_THREADS];
            MvmThreadData thread_data[NUM_THREADS];
            uint32_t items_per_thread = 512 / NUM_THREADS;
            
            // Create threads
            for (int t = 0; t < NUM_THREADS; t++) {
                thread_data[t].full_prec_res = full_prec_res;
                thread_data[t].Xi_buf = this->Xi_buf;
                thread_data[t].weights = this->weights;
                thread_data[t].j = j;
                thread_data[t].sec = sec;
                thread_data[t].sec_reuse = sec_reuse;
                thread_data[t].sec_mask = sec_mask;
                thread_data[t].la_active = local_array[t] != 0;
                thread_data[t].sec_rep = sec_rep;
                thread_data[t].layer = layer;
                thread_data[t].start_i = t * items_per_thread;
                thread_data[t].end_i = (t == NUM_THREADS - 1) ? 512 : (t + 1) * items_per_thread;
                
                pthread_create(&threads[t], NULL, mvm_thread_worker, &thread_data[t]);
            }
            
            // Wait for all threads to complete
            for (int t = 0; t < NUM_THREADS; t++) {
                pthread_join(threads[t], NULL);
            }
        }
    }

    // Just for first debug purposes - REMOVE!!
    /* for (uint32_t i=0; i<512; i++){
        this->pcm->trace.msg(vp::TraceLevel::DEBUG, "full_prec_res[%d] = %d\n", i, full_prec_res[i]);
    } */

    // Analog result: exact sums plus noise
    double noisy_full_prec_res[512];
    std::copy(full_prec_res, full_prec_res+512, noisy_full_prec_res);
    this->add_noise(noisy_full_prec_res, sectors, active_sectors, layer, sec_mask, sec_reuse, sec_rep);

    // Requantize full precision results to out_bits (round to nearest, ties to even) and write to output buffer
    for (uint32_t i=0; i<512; i++){
        int64_t y = std::llrint(noisy_full_prec_res[i] * this->requant_scale);
        this->Yi[i] = (int16_t)std::clamp<int64_t>(y, this->out_min, this->out_max);
    }

    pcm->trace.msg(vp::TraceLevel::DEBUG, "Finished MVM computation\n");
}

// Stream the requantized MVM results (int16) of the active local arrays out to memory.
// Each local array produces 128 outputs, i.e. 256 B = 32 chunks of 8 B. The output
// streamer only advances on written chunks, so results of active local arrays end up
// packed in memory. Returns the latency of the data movement.
int Pcm_HWPE_Engine::stream_out_results() {
    const uint32_t chunk_bytes = 8;
    const uint32_t n_chunks = sizeof(this->Yi) / chunk_bytes;
    const uint32_t chunks_per_la = n_chunks / 4;
    int latency = 0;

    this->pcm->trace.msg(vp::TraceLevel::DEBUG, "Streaming out results...\n");
    for (uint32_t i=0; i<n_chunks; i++) {
        if (this->local_array[i / chunks_per_la] != 0)
            latency += this->pcm->out_stream.rw_data(chunk_bytes, (void *)((uint8_t *)this->Yi + chunk_bytes*i), -1);
    }

    return latency;
}

vp::IoReqStatus Pcm_HWPE_Engine::handle_compute(
    Pcm_HWPE        *pcm,
    uint8_t         ext_addr,
    bool            ext_write,
    bool            ext_data_in_shift,
    uint64_t        ext_data_in,
    uint64_t        ext_data_out,
    int             *latency
){     
    this->pcm = pcm;
    uint8_t sectors[4] = {0,0,0,0};
    uint8_t active_sectors = 0;
    uint8_t sec_reps = 0;
    uint16_t sec_mask = 0;
    std::fill(this->local_array, this->local_array+4, 0);
    
    // Detect active sectors
    sectors[0] = (this->pcm->job.regs[PCM_JOB_REG_IDX(PCM_HWPE_ACT_SECT_0)]) & 0x0F;
    sectors[1] = (this->pcm->job.regs[PCM_JOB_REG_IDX(PCM_HWPE_ACT_SECT_1)]) & 0x0F;
    sectors[2] = (this->pcm->job.regs[PCM_JOB_REG_IDX(PCM_HWPE_ACT_SECT_2)]) & 0x0F;
    sectors[3] = (this->pcm->job.regs[PCM_JOB_REG_IDX(PCM_HWPE_ACT_SECT_3)]) & 0x0F;

    for (uint32_t sec=0; sec<4; sec++){
        pcm->trace.msg(vp::TraceLevel::DEBUG, "sector[%d] = %x\n", sec, sectors[sec]);
        if(sectors[sec] != 0){
            active_sectors++;

            // Detect active local array
            for (uint32_t la=0; la<4; la++) {
                local_array[la] = sectors[sec] & (1 << la);
                this->pcm->trace.msg(vp::TraceLevel::DEBUG, "la[%d] = %x\n", la, local_array[la]);
            }
        }

        sec_mask |= (sectors[sec] != 0) << (sec*4);
    }

    this->pcm->trace.msg(vp::TraceLevel::DEBUG, "sec_mask = %.4x\n", sec_mask);

    // Calculate the re-use factor of each sector
    sec_reps = 4/active_sectors;

    // Refill factor, i.e. number of 64-bit requests to do to fill the Xi buffer for 1 computation
    uint32_t refill_factor = (128 * active_sectors * sec_reps)/8;

    // Clear HWPE status register
    this->pcm->register_file[PCM_HWPE_STATUS>>2] = 0x0;

    this->pcm->trace.msg(vp::TraceLevel::DEBUG, "HWPE_STATUS = 0x%x\n", this->pcm->register_file[PCM_HWPE_STATUS>>2]);
    
    this->pcm->trace.msg(vp::TraceLevel::DEBUG, "active_sectors = %d,sec_reps = %d, refill_factor= %d\n", active_sectors, sec_reps, refill_factor);

    // Initial fill of the Xi buffer
    this->pcm->trace.msg(vp::TraceLevel::DEBUG, "Filling Xi buffer\n");
    for (int8_t i = 0; i<refill_factor; i++) {
            *latency += this->pcm->inp_stream.rw_data(8, (void *)(this->Xi_buf+i*8), -1);
    }

    // Read Xi buffer - just for debugging
    /* for (int i = 0; i < 512; i++)
    {
        this->pcm->trace.msg(vp::TraceLevel::DEBUG, "Xi_buf[%d] = %d\n", i, (int8_t)this->Xi_buf[i]);
    } */
    

    /********************************************************************************************
    *                                   COMPUTE PIPELINE                                        *
    * We assume that, when the pipeline is full, the stream in/out is masked by the latency for *
    * the MVM computation so we pay only the latency related to the actual computation of each  *
    * MVM.                                                                                      *
    ********************************************************************************************/
    this->compute_mvm(this->pcm, sec_mask, false, 0);
    *latency += this->mvm_latency;

    this->stream_out_results();

    // Weights re-use
    if (sec_reps > 1) {
        for (uint8_t rep=1; rep<sec_reps; rep++) {

            this->compute_mvm(this->pcm, sec_mask, true, rep);
            *latency += this->mvm_latency;

            this->stream_out_results();
        }
    }

    for(uint32_t j=1; j<(this->pcm->job.regs[PCM_JOB_REG_IDX(PCM_HWPE_NUM_JOBS)]); j++) {
        // Refill Xi buffer
        for (int8_t i = 0; i<refill_factor; i++) {
                this->pcm->inp_stream.rw_data(8, (void *)(this->Xi_buf+i*8), -1);
        }

        // Reading Xi buffer, just for debugging
        /* for (int i = 0; i < 512; i++)
        {
            this->pcm->trace.msg(vp::TraceLevel::DEBUG, "Xi_buf[%d] = %d\n", i, (int8_t)this->Xi_buf[i]);
        } */

        // Compute MVM
        this->compute_mvm(this->pcm, sec_mask, false, 0);
        *latency += mvm_latency;

        // Stream outputs (we take into account the latency for the last stream out)
        if(j<(this->pcm->job.regs[PCM_JOB_REG_IDX(PCM_HWPE_NUM_JOBS)])-1)
            this->stream_out_results();

        // Weights re-use
        if (sec_reps > 1) {
            for (uint8_t rep=1; rep<sec_reps; rep++) {
                this->compute_mvm(this->pcm, sec_mask, true, rep);
                *latency += this->mvm_latency;

                if(j<(this->pcm->job.regs[PCM_JOB_REG_IDX(PCM_HWPE_NUM_JOBS)])-1)
                    this->stream_out_results();
            }
        }
    }

    if((this->pcm->job.regs[PCM_JOB_REG_IDX(PCM_HWPE_TOTAL_LENGTH)] % refill_factor) != 0) {
        this->pcm->trace.msg(vp::TraceLevel::DEBUG, "Total length = %d, total_length % %d = %d\n", (this->pcm->job.regs[PCM_JOB_REG_IDX(PCM_HWPE_TOTAL_LENGTH)]), refill_factor, (this->pcm->job.regs[PCM_JOB_REG_IDX(PCM_HWPE_TOTAL_LENGTH)] % refill_factor));
        this->pcm->trace.fatal("Leftovers still not implemented!! Please zero-pad your inputs/outputs\n");
    }

    // Last stream out: we take into account the latency for this data movement
    *latency += this->stream_out_results();
   
    return vp::IO_REQ_OK;
}

int Pcm_HWPE_Engine::handle_config(
    Pcm_HWPE    *pcm,
    uint32_t    ext_ctrl_addr,
    uint32_t    *ext_ctrl,
    bool        ext_write_ctrl
){
    this->pcm = pcm;
    this->ext_ctrl_addr = ext_ctrl_addr;
    this->ext_ctrl = ext_ctrl;
    this-> ext_write_ctrl = ext_write_ctrl;
    uint8_t cmd;

    int latency = 0;

    this->pcm->trace.msg(vp::TraceLevel::DEBUG, "Configuration handler\n");

    // Initialize weights
    js::Config *stim_file_conf = this->pcm->get_js_config()->get("stim_file");
    if (stim_file_conf != NULL)
    {
        string path = stim_file_conf->get_str();
        if (path != "")
        {
            this->pcm->trace.msg("Preloading Memory with stimuli file (path: %s)\n", path.c_str());
            
            std::ifstream file(path);
            std::string line;
            uint32_t idx = 0;
            const uint32_t max_weights = PCM_NUM_LAYERS * 512 * 512;

            while (std::getline(file, line) && idx < max_weights) {
                std::stringstream ss(line);
                std::string value_str;
                while (std::getline(ss, value_str, ',') && idx < max_weights) {
                    int val = std::stoi(value_str);
                    if (val < -128 || val > 127) {
                        this->pcm->trace.warning("Weight value out of int8_t range: %d at index %d\n", val, idx);
                    }
                    this->weights[idx++] = static_cast<int8_t>(val);
                }
            }
            
            this->pcm->trace.msg(vp::TraceLevel::DEBUG, "Loaded %d layers from stimuli file\n", idx/(512*512));
        }
        else
        {
            this->pcm->trace.msg(vp::TraceLevel::DEBUG, "No path specified, preloading PCM weights with all ones\n");
            std::fill(this->weights, this->weights+(PCM_NUM_LAYERS*512*512), 1);
        }
    }
    
    if(this->ext_write_ctrl){
        if (this->ext_ctrl_addr == STATUS_REGISTER){
            this->pcm->trace.fatal("Trying to write RO User Register 0!!\n");
            return 0;
        } else if (this->ext_ctrl_addr == CMD_REGISTER) {
            this->pcm->trace.msg(vp::TraceLevel::DEBUG, "Setting command register to 0x%x\n", *ext_ctrl);
            this->user_registers[1] = *ext_ctrl;

            cmd = ((this->user_registers[1]) >> 24) & 0xFF;

            this->pcm->trace.msg(vp::TraceLevel::DEBUG, "Set command: 0x%x\n", cmd);

            if (cmd == COMPUTE_CMD)
            {                
                this->handle_compute(
                    this->pcm,
                    this->ext_addr,
                    this->ext_write,
                    this->ext_data_in_shift,
                    this->ext_data_in,
                    this->ext_data_out,
                    &latency
                );

                return latency;
            } else if (cmd == ABORT_CMD)
            {
                // ABORT command still not implemented
                this->pcm->trace.fatal("ABORT command not implemented!!\n");
                return 0;
            } else
            {
                return 0;
            }
        } else {
            this->pcm->trace.fatal("Trying to access invalid address!!\n");
            return 0;
        }
    } else {
        switch (this->ext_ctrl_addr)
        {
        case STATUS_REGISTER:
            this->pcm->trace.msg(vp::TraceLevel::DEBUG, "Reading Engine status register, value: 0x%x\n", this->user_registers[0]);
            *(uint32_t *)this->ext_ctrl = this->user_registers[0];
            break;
        case CMD_REGISTER:
            this->pcm->trace.msg(vp::TraceLevel::DEBUG, "Reading Engine status register, value: 0x%x\n", this->user_registers[0]);
            *(uint32_t *)this->ext_ctrl = this->user_registers[1];
            break;
        default:
            this->pcm->trace.fatal("Trying to access invalid address!!\n");
            return vp::IO_REQ_INVALID;
            break;
        }

        return 0;
    }

    return 0;
}