#include <iostream>
#include <string.h>
#include "yesense_decoder_comm.h"
#include "yesense_decoder.h"

// ===========================================================================


// ===========================================================================
namespace yesense{

yesense_decoder::yesense_decoder()
{
    memset(decode_data, 0, DATA_BUF_SIZE);
    decode_buf_len = 0u;
    std_out_decoder = new yis_std_out_decoder();

    cmd_info.flg        = 0u;
    cmd_info.result     = 0x00u;
    cmd_info.data_class = 0x00u;
}

yesense_decoder::~yesense_decoder()
{

}

int yesense_decoder::data_proc(unsigned char *data, unsigned int len, yis_out_data_t *result)
{   
    int ret = analysis_ok;

    if(len > DATA_BUF_SIZE)
    {
        return buf_full;
    }

    // Recover from a backlog instead of rejecting every subsequent read.
    if(decode_buf_len > DATA_BUF_SIZE - len)
    {
        decode_buf_len = 0u;
    }
    memcpy(decode_data + decode_buf_len, data, len);
    decode_buf_len += len;

    // start decoding
    ret = std_out_decoder->data_proc(decode_data, decode_buf_len, result);
    const msg_idx_t *idx = std_out_decoder->msg_idx_obt();
    if(no_header == ret && !cmd_info.flg)
    {
        // The final byte may be the start of a split Yesense header.
        const bool keep = decode_buf_len && decode_data[decode_buf_len - 1] == 0x59;
        decode_buf_len = keep ? 1u : 0u;
        if(keep) decode_data[0] = 0x59;
    }
    else if(crc_err == ret)
    {
        // end_idx is only valid after a successful CRC check.
        clear_buf_data(0u, idx->st_idx);
    }
    else if(analysis_ok == ret)
    {
        clear_buf_data(0u, idx->end_idx);
    }
    else if(data_len_err == ret && idx->st_idx > 0u)
    {
        clear_buf_data(0u, idx->st_idx - 1u);
    }

    // reserved for command decoder
    // if(cmd_info.flg)
    // {

    // }

    return ret;
}

int yesense_decoder::clear_buf_data(unsigned int st_idx, unsigned int end_idx)
{
    unsigned int cnt = 0u;

    if(st_idx > end_idx || end_idx >= decode_buf_len)
    {
        return para_err;
    }

    cnt = end_idx - st_idx + 1u;
    if(cnt >= DATA_BUF_SIZE)
    {
        memset(decode_data, 0u, DATA_BUF_SIZE);
        decode_buf_len = 0u;
    }
    else
    {
        memmove(decode_data + st_idx, decode_data + end_idx + 1u, decode_buf_len - 1 - end_idx);
        decode_buf_len -= cnt;
    }

    return analysis_ok;
}

}
