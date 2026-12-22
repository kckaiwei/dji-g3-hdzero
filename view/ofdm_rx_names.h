/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Gives one build of ofdm_frontend.c its own names: RX_NAME(x) is defined by the file that includes this one. */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE         /* as ofdm_frontend.c has it, before the first system header */
#endif
#define ofdm_frontend_create             RX_NAME(create)
#define ofdm_frontend_destroy            RX_NAME(destroy)
#define ofdm_frontend_push               RX_NAME(push)
#define ofdm_frontend_push_resampled     RX_NAME(push_resampled)
#define ofdm_frontend_push_resampled_f16 RX_NAME(push_resampled_f16)
#define ofdm_frontend_push_iq44_direct   RX_NAME(push_iq44_direct)
#define ofdm_frontend_push_iq88_direct   RX_NAME(push_iq88_direct)
#define ofdm_frontend_push_iq66_direct   RX_NAME(push_iq66_direct)
#define ofdm_frontend_push_s2_pkt        RX_NAME(push_s2_pkt)
#define ofdm_frontend_set_row_cb         RX_NAME(set_row_cb)
#define ofdm_frontend_came               RX_NAME(came)
#define ofdm_frontend_row_came           RX_NAME(row_came)
#define ofdm_frontend_set_doubt          RX_NAME(set_doubt)
#define ofdm_frontend_start_thread       RX_NAME(start_thread)
#define ofdm_frontend_drain              RX_NAME(drain)
#define ofdm_frontend_antenna_changed    RX_NAME(antenna_changed)
#define ofdm_frontend_status             RX_NAME(status)
#define ofdm_frontend_osd                RX_NAME(osd)
#define ofdm_frontend_diag               RX_NAME(diag)
#define ofdm_channel_gain                ofdm_v3_channel_gain     /* the flown receiver's and v3's are the same */
