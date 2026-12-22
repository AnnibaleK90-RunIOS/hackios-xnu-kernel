    /* 6g. QMI_LOC GET_SUPPORTED_MSGS/FIELDS, INFORM_CLIENT_REV, REG_EVENTS fallback, & indications. */
    {
        bool rev_done = false, reg_ok = false, retry_min = false;
        static const uint8_t sup_msgs[24] = { 0x16, 0x00, 0x00, 0x00, 0x00, 0xc0, 0xff, 0xff };
        static const uint8_t sup_flds[4] = { 0x02, 0x01, 0x00, 0x00 };
        tp = 0; svc_tlv_put_result(tlvs, sizeof(tlvs), &tp, 0u, 0u);
        svc_tlv_put(tlvs, sizeof(tlvs), &tp, 0x10u, sup_msgs, (uint16_t)sizeof(sup_msgs));
        modem_loc_handle_rx(0x02u, 11u, 0x001eu, tlvs, (uint16_t)tp, &rev_done, &reg_ok, &retry_min);
        assert(!rev_done);
        tp = 0; svc_tlv_put_result(tlvs, sizeof(tlvs), &tp, 0u, 0u);
        svc_tlv_put(tlvs, sizeof(tlvs), &tp, 0x10u, sup_flds, (uint16_t)sizeof(sup_flds));
        modem_loc_handle_rx(0x02u, 12u, 0x001fu, tlvs, (uint16_t)tp, &rev_done, &reg_ok, &retry_min);
        tp = 0; svc_tlv_put_result(tlvs, sizeof(tlvs), &tp, 0u, 0u);
        modem_loc_handle_rx(0x02u, 13u, 0x0020u, tlvs, (uint16_t)tp, &rev_done, &reg_ok, &retry_min);
        assert(rev_done && modem_loc_diag.loc_rev == 2u);
        tp = 0; svc_tlv_put_u32(tlvs, sizeof(tlvs), &tp, 0x01u, 3u);
        modem_loc_handle_rx(0x04u, 0u, 0x0020u, tlvs, (uint16_t)tp, &rev_done, &reg_ok, &retry_min);

        tp = 0; svc_tlv_put_result(tlvs, sizeof(tlvs), &tp, 1u, 48u);
        modem_loc_handle_rx(0x02u, 14u, 0x0021u, tlvs, (uint16_t)tp, &rev_done, &reg_ok, &retry_min);
        assert(!reg_ok && retry_min);

        retry_min = false;
        tp = 0; svc_tlv_put_result(tlvs, sizeof(tlvs), &tp, 0u, 0u);
        modem_loc_handle_rx(0x02u, 15u, 0x0021u, tlvs, (uint16_t)tp, &rev_done, &reg_ok, &retry_min);
        assert(reg_ok && !retry_min);

        tp = 0; svc_tlv_put_u32(tlvs, sizeof(tlvs), &tp, 0x01u, 0u);
        svc_tlv_put_u8(tlvs, sizeof(tlvs), &tp, 0x02u, 1u);
        svc_tlv_put_u64(tlvs, sizeof(tlvs), &tp, 0x10u, 0x4042c00000000000ULL);
        svc_tlv_put_u64(tlvs, sizeof(tlvs), &tp, 0x11u, 0x405e000000000000ULL);
        modem_loc_handle_rx(0x04u, 0u, 0x0024u, tlvs, (uint16_t)tp, NULL, &reg_ok, NULL);
        tp = 0; svc_tlv_put_u8(tlvs, sizeof(tlvs), &tp, 0x10u, 6u);
        modem_loc_handle_rx(0x04u, 0u, 0x0025u, tlvs, (uint16_t)tp, NULL, &reg_ok, NULL);
        tp = 0; svc_tlv_put(tlvs, sizeof(tlvs), &tp, 0x01u, "$GPGGA,123456.00,3723.2475,N,12158.3416,W", 41u);
        modem_loc_handle_rx(0x04u, 0u, 0x0026u, tlvs, (uint16_t)tp, NULL, &reg_ok, NULL);
        tp = 0; svc_tlv_put_u32(tlvs, sizeof(tlvs), &tp, 0x01u, 1u);
        modem_loc_handle_rx(0x04u, 0u, 0x002bu, tlvs, (uint16_t)tp, NULL, &reg_ok, NULL);
        modem_loc_handle_rx(0x04u, 0u, 0x002cu, tlvs, (uint16_t)tp, NULL, &reg_ok, NULL);

        char loc_st[256] = { 0 };
        modem_format_loc_status(loc_st, sizeof(loc_st), reg_ok, true);
        assert(strcmp(loc_st, "dms_mode=3 dms_err=58 uim_card=1 uim_err=0 loc_reg=1 loc_fb=1 loc_err=0 loc_rev=3 loc_sv=6 loc_eng=1 loc_fix=1 "
            "gnss_meas=0 gnss_sig=0 gnss_used=0 gnss_cn0_max=0 gnss_cn0_top4=0 gnss_seq=0") == 0);
    }
