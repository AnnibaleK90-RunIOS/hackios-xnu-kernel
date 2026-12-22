/* Standalone QMI submission and pending transaction publication under modem_lock. */
static int
modem_qmi_send_ex(unsigned slot_idx, uint16_t msg_id, const void *tlvs, uint16_t tlv_len, uint16_t *sent_txn)
{
	struct qmi_svc_slot *s = &qmi_slots[slot_idx];
	uint8_t buf[512];

	if (!s->online || s->qrtr_port == NULL) {
		return ENOTCONN;
	}
	uint16_t txn = (uint16_t)(s->next_txn + 1u);
	if (slot_idx == SLOT_WMS) {
		txn = modem_wms_next_txn(s->next_txn);
		if (txn == 0) {
			return EBUSY;
		}
	} else if (txn == 0) {
		txn = 1;
	}
	s->next_txn = txn;
	size_t n = annibale_qmi_encode_msg(buf, sizeof(buf), 0x00, txn, msg_id, tlvs, tlv_len);
	if (n == 0) {
		return EINVAL;
	}
	int error = annibale_qrtr.send(s->qrtr_port, s->node, s->port, buf, n);
	if (slot_idx == SLOT_UIM && msg_id == QMI_UIM_VERIFY_PIN) {
		(void)memset_s(buf, sizeof(buf), 0, sizeof(buf));
	}
	modem_nas_trace_sent(slot_idx, msg_id, txn, error);
	if (error == 0) {
		if (sent_txn != NULL) {
			*sent_txn = txn;
		}
		modem_wds_diag_sent(slot_idx, msg_id);
		if (slot_idx == SLOT_NAS && msg_id == QMI_NAS_GET_SERVING_SYSTEM) {
			nas_serving_txn = txn;
		} else if (slot_idx == SLOT_DMS &&
		    (msg_id == QMI_DMS_GET_OPERATING_MODE || msg_id == QMI_DMS_SET_OPERATING_MODE)) {
			dms_pending_txn = txn;
			dms_pending_message = msg_id;
		} else if (slot_idx == SLOT_WMS && msg_id == QMI_WMS_RAW_SEND) {
			modem_wms_track_send(txn);
		}
	}
	return error;
}

static int
modem_qmi_send(unsigned slot_idx, uint16_t msg_id, const void *tlvs, uint16_t tlv_len)
{
	return modem_qmi_send_ex(slot_idx, msg_id, tlvs, tlv_len, NULL);
}
