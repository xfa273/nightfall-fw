#include "nvm_trace_log.h"

#include <string.h>

#define NVM_TRACE_LOG_HEADER_PREFIX_BYTES (16U)

/* A full v6 base and three updates. Do not quantize again on storage. */
typedef struct __attribute__((packed)) {
    uint8_t control[offsetof(nvm_trace_log_record_t, reserved_i32_0) -
                    offsetof(nvm_trace_log_record_t, timestamp_ms)];
    uint8_t outputs[offsetof(nvm_trace_log_record_t, adc_fr) -
                    offsetof(nvm_trace_log_record_t, encoder_l)];
    uint16_t flags;
} path_update_t;

typedef struct __attribute__((packed)) {
    nvm_trace_log_record_t base;
    path_update_t updates[NVM_TRACE_PATH_GROUP - 1U];
} path_group_t;

_Static_assert(sizeof(path_group_t) == 278U, "long trace storage layout");

static int is_path(uint32_t version) {
    return version == NVM_TRACE_PATH_VERSION || version == NVM_TRACE_PATH_INCOMPLETE;
}

static uint32_t path_capacity(const nvm_area_info_t* area) {
    return ((area->size_bytes - sizeof(nvm_trace_log_header_t)) /
            sizeof(path_group_t)) * NVM_TRACE_PATH_GROUP;
}

static uint32_t ring_capacity(const nvm_area_info_t* area) {
    return (area->size_bytes - sizeof(nvm_trace_log_header_t)) / sizeof(nvm_trace_log_record_t);
}

static uint32_t path_offset(uint32_t seq) {
    return sizeof(nvm_trace_log_header_t) + (seq / NVM_TRACE_PATH_GROUP) * sizeof(path_group_t);
}

static uint32_t nvm_trace_log_checksum(const uint8_t* data, uint32_t len) {
    uint32_t sum = 0U;
    uint32_t i;

    for (i = 0U; i < len; ++i) {
        sum += data[i];
    }
    return sum;
}

static nvm_status_t nvm_trace_log_get_area(nvm_area_info_t* out) {
    nvm_status_t st;

    if (out == NULL) {
        return NVM_STATUS_INVALID_ARG;
    }

    st = nvm_get_area_info(NVM_AREA_TRACE_LOG, out);
    if (st != NVM_STATUS_OK) {
        return st;
    }
    if (out->size_bytes < sizeof(nvm_trace_log_header_t)) {
        return NVM_STATUS_UNSUPPORTED;
    }
    return NVM_STATUS_OK;
}

static nvm_status_t nvm_trace_log_validate_header(const nvm_trace_log_header_t* header,
                                                  const nvm_area_info_t* area,
                                                  uint32_t* out_capacity) {
    const uint8_t* payload;
    uint32_t payload_len;
    uint32_t calc_crc;
    uint32_t expected_capacity;

    if ((header == NULL) || (area == NULL)) {
        return NVM_STATUS_INVALID_ARG;
    }

    if (header->magic != NVM_TRACE_LOG_MAGIC) {
        return NVM_STATUS_NOT_FOUND;
    }
    if (header->version != NVM_TRACE_LOG_SCHEMA_VERSION &&
        !is_path(header->version)) {
        return NVM_STATUS_INTEGRITY_ERROR;
    }
    if (header->length != sizeof(nvm_trace_log_header_t)) {
        return NVM_STATUS_INTEGRITY_ERROR;
    }
    if (header->record_size != sizeof(nvm_trace_log_record_t)) {
        return NVM_STATUS_INTEGRITY_ERROR;
    }

    expected_capacity = is_path(header->version) ?
        path_capacity(area) : ring_capacity(area);
    if (is_path(header->version) &&
        (header->total_records > expected_capacity ||
         header->write_index != (header->total_records == expected_capacity ? 0U : header->total_records))) {
        return NVM_STATUS_INTEGRITY_ERROR;
    }
    if (expected_capacity == 0U) {
        return NVM_STATUS_UNSUPPORTED;
    }
    if (header->record_capacity != expected_capacity) {
        return NVM_STATUS_INTEGRITY_ERROR;
    }
    if (header->write_index >= header->record_capacity) {
        return NVM_STATUS_INTEGRITY_ERROR;
    }

    payload = ((const uint8_t*)header) + NVM_TRACE_LOG_HEADER_PREFIX_BYTES;
    payload_len = header->length - NVM_TRACE_LOG_HEADER_PREFIX_BYTES;
    calc_crc = nvm_trace_log_checksum(payload, payload_len);
    if (calc_crc != header->crc) {
        return NVM_STATUS_INTEGRITY_ERROR;
    }

    if (out_capacity != NULL) {
        *out_capacity = expected_capacity;
    }
    return NVM_STATUS_OK;
}

static void nvm_trace_log_finalize_header(nvm_trace_log_header_t* header) {
    const uint8_t* payload;
    uint32_t payload_len;

    header->crc = 0U;
    payload = ((const uint8_t*)header) + NVM_TRACE_LOG_HEADER_PREFIX_BYTES;
    payload_len = header->length - NVM_TRACE_LOG_HEADER_PREFIX_BYTES;
    header->crc = nvm_trace_log_checksum(payload, payload_len);
}

void nvm_trace_log_export_header(nvm_trace_log_header_t* header) {
    header->version = NVM_TRACE_LOG_SCHEMA_VERSION;
    nvm_trace_log_finalize_header(header);
}

uint32_t nvm_trace_ring_capacity(void) {
    nvm_area_info_t area;
    return nvm_trace_log_get_area(&area) == NVM_STATUS_OK ? ring_capacity(&area) : 0U;
}

uint32_t nvm_trace_path_capacity(void) {
    nvm_area_info_t area;
    return nvm_trace_log_get_area(&area) == NVM_STATUS_OK ? path_capacity(&area) : 0U;
}

/* Invalidate the prior layout before reusing any of its bytes. An interrupted
 * replacement exposes at most the committed prefix, never mixed offsets. */
static nvm_status_t reset_to_ring(nvm_trace_log_header_t* h, const nvm_area_info_t* area) {
    h->version = NVM_TRACE_LOG_SCHEMA_VERSION;
    h->record_capacity = ring_capacity(area);
    h->total_records = 0U;
    h->write_index = 0U;
    nvm_trace_log_finalize_header(h);
    return nvm_write(NVM_AREA_TRACE_LOG, 0U, h, sizeof(*h));
}

static void apply_update(nvm_trace_log_record_t* row, const path_update_t* update) {
    memcpy(&row->timestamp_ms, update->control, sizeof(update->control));
    memcpy(&row->encoder_l, update->outputs, sizeof(update->outputs));
    row->flags = update->flags;
}

nvm_status_t nvm_trace_path_save(uint32_t count, uint8_t truncated, nvm_trace_path_next_t next) {
    nvm_area_info_t area;
    nvm_trace_log_header_t h;
    nvm_status_t st = nvm_trace_log_get_area(&area);
    if (st != NVM_STATUS_OK) return st;
    if (!next || count == 0U || count > path_capacity(&area)) return NVM_STATUS_INVALID_ARG;
    st = nvm_trace_log_get_header(&h);
    if (st != NVM_STATUS_OK) return st;

    for (uint32_t seq = 0; seq < count; seq += NVM_TRACE_PATH_GROUP) {
        path_group_t group = {0};
        st = next(&group.base);
        if (st != NVM_STATUS_OK) return st;
        if (group.base.seq != seq) return NVM_STATUS_INTEGRITY_ERROR;
        for (uint32_t j = 1; j < NVM_TRACE_PATH_GROUP && seq + j < count; ++j) {
            nvm_trace_log_record_t row, check = group.base;
            path_update_t* update = &group.updates[j - 1U];
            st = next(&row);
            if (st != NVM_STATUS_OK) return st;
            memcpy(update->control, &row.timestamp_ms, sizeof(update->control));
            memcpy(update->outputs, &row.encoder_l, sizeof(update->outputs));
            update->flags = row.flags;
            check.seq = seq + j;
            apply_update(&check, update);
            if (memcmp(&check, &row, sizeof(row)) != 0) return NVM_STATUS_INTEGRITY_ERROR;
        }
        if (seq == 0U) {
            st = reset_to_ring(&h, &area);
            if (st != NVM_STATUS_OK) return st;
        }
        /* SPI2 masks TIM5 per transfer. Keep the same 104-byte maximum
         * transaction size as the original ring, even with motors off. */
        uint32_t offset = path_offset(seq);
        st = nvm_write(NVM_AREA_TRACE_LOG, offset, &group.base, sizeof(group.base));
        if (st != NVM_STATUS_OK) return st;
        offset += sizeof(group.base);
        for (uint32_t j = 1; j < NVM_TRACE_PATH_GROUP && seq + j < count; ++j) {
            st = nvm_write(NVM_AREA_TRACE_LOG, offset, &group.updates[j - 1U], sizeof(path_update_t));
            if (st != NVM_STATUS_OK) return st;
            offset += sizeof(path_update_t);
        }
        uint32_t written = seq + NVM_TRACE_PATH_GROUP;
        if (written < count && written % 128U == 0U) {
            h.version = NVM_TRACE_PATH_INCOMPLETE;
            h.record_capacity = path_capacity(&area);
            h.total_records = h.write_index = written;
            nvm_trace_log_finalize_header(&h);
            st = nvm_trace_log_commit_header(&h);
            if (st != NVM_STATUS_OK) return st;
        }
    }
    h.version = truncated ? NVM_TRACE_PATH_INCOMPLETE : NVM_TRACE_PATH_VERSION;
    h.record_capacity = path_capacity(&area);
    h.total_records = count;
    h.write_index = count % h.record_capacity;
    nvm_trace_log_finalize_header(&h);
    return nvm_trace_log_commit_header(&h);
}

nvm_status_t nvm_trace_log_format(void) {
    nvm_area_info_t area;
    nvm_trace_log_header_t header;
    nvm_status_t st;

    st = nvm_trace_log_get_area(&area);
    if (st != NVM_STATUS_OK) {
        return st;
    }

    memset(&header, 0, sizeof(header));
    header.magic = NVM_TRACE_LOG_MAGIC;
    header.version = NVM_TRACE_LOG_SCHEMA_VERSION;
    header.length = sizeof(header);
    header.record_size = sizeof(nvm_trace_log_record_t);
    header.record_capacity =
        (area.size_bytes - (uint32_t)sizeof(nvm_trace_log_header_t)) / (uint32_t)sizeof(nvm_trace_log_record_t);
    header.write_index = 0U;
    header.total_records = 0U;
    nvm_trace_log_finalize_header(&header);

    st = nvm_erase(NVM_AREA_TRACE_LOG);
    if (st != NVM_STATUS_OK) {
        return st;
    }

    return nvm_write(NVM_AREA_TRACE_LOG, 0U, &header, sizeof(header));
}

nvm_status_t nvm_trace_log_get_header(nvm_trace_log_header_t* out) {
    nvm_area_info_t area;
    nvm_status_t st;

    if (out == NULL) {
        return NVM_STATUS_INVALID_ARG;
    }

    st = nvm_trace_log_get_area(&area);
    if (st != NVM_STATUS_OK) {
        return st;
    }

    st = nvm_read(NVM_AREA_TRACE_LOG, 0U, out, sizeof(*out));
    if (st != NVM_STATUS_OK) {
        return st;
    }

    return nvm_trace_log_validate_header(out, &area, NULL);
}

nvm_status_t nvm_trace_log_append(const nvm_trace_log_record_t* record) {
    nvm_trace_log_header_t header;
    nvm_status_t st;

    if (record == NULL) {
        return NVM_STATUS_INVALID_ARG;
    }

    st = nvm_trace_log_get_header(&header);
    if (st != NVM_STATUS_OK) {
        return st;
    }

    return nvm_trace_log_append_cached(&header, record, 1U);
}

nvm_status_t nvm_trace_log_open(nvm_trace_log_header_t* out) {
    nvm_area_info_t area;
    nvm_status_t st;
    const uint8_t* bytes;
    uint32_t i;

    if (out == NULL) {
        return NVM_STATUS_INVALID_ARG;
    }
    st = nvm_trace_log_get_area(&area);
    if (st != NVM_STATUS_OK) {
        return st;
    }
    st = nvm_read(NVM_AREA_TRACE_LOG, 0U, out, sizeof(*out));
    if (st != NVM_STATUS_OK) {
        return st;
    }
    st = nvm_trace_log_validate_header(out, &area, NULL);
    if (st != NVM_STATUS_NOT_FOUND) {
        return st;
    }

    bytes = (const uint8_t*)out;
    if ((bytes[0] != 0x00U) && (bytes[0] != 0xFFU)) {
        return st;
    }
    for (i = 1U; i < sizeof(*out); ++i) {
        if (bytes[i] != bytes[0]) {
            return st;
        }
    }

    st = nvm_trace_log_format();
    return (st == NVM_STATUS_OK) ? nvm_trace_log_get_header(out) : st;
}

nvm_status_t nvm_trace_log_commit_header(const nvm_trace_log_header_t* header) {
    nvm_area_info_t area;
    nvm_trace_log_header_t next;
    nvm_status_t st;

    if (header == NULL) {
        return NVM_STATUS_INVALID_ARG;
    }

    st = nvm_trace_log_get_area(&area);
    if (st != NVM_STATUS_OK) {
        return st;
    }
    st = nvm_trace_log_validate_header(header, &area, NULL);
    if (st != NVM_STATUS_OK) {
        return st;
    }

    next = *header;
    nvm_trace_log_finalize_header(&next);
    return nvm_write(NVM_AREA_TRACE_LOG, 0U, &next, sizeof(next));
}

nvm_status_t nvm_trace_log_append_cached(nvm_trace_log_header_t* header,
                                         const nvm_trace_log_record_t* record,
                                         uint8_t commit_header) {
    nvm_area_info_t area;
    nvm_trace_log_header_t next;
    uint32_t write_pos;
    uint32_t record_offset;
    nvm_status_t st;

    if ((header == NULL) || (record == NULL)) {
        return NVM_STATUS_INVALID_ARG;
    }

    st = nvm_trace_log_get_area(&area);
    if (st != NVM_STATUS_OK) {
        return st;
    }

    st = nvm_trace_log_validate_header(header, &area, NULL);
    if (st != NVM_STATUS_OK) {
        return st;
    }

    next = *header;
    if (is_path(next.version)) {
        /* The first actual short-run/search write replaces a path snapshot.
         * Merely opening the log, including on reboot, never changes it. */
        st = reset_to_ring(&next, &area);
        if (st != NVM_STATUS_OK) return st;
    }
    write_pos = next.write_index;
    record_offset = (uint32_t)sizeof(nvm_trace_log_header_t) + write_pos * (uint32_t)sizeof(nvm_trace_log_record_t);

    st = nvm_write(NVM_AREA_TRACE_LOG, record_offset, record, sizeof(*record));
    if (st != NVM_STATUS_OK) {
        return st;
    }

    next.write_index = (write_pos + 1U) % next.record_capacity;
    /* Lifetime count spans runs/reboots; never wrap a full ring to empty. */
    if (next.total_records < UINT32_MAX) {
        next.total_records += 1U;
    }
    nvm_trace_log_finalize_header(&next);

    if (commit_header != 0U) {
        st = nvm_write(NVM_AREA_TRACE_LOG, 0U, &next, sizeof(next));
        if (st != NVM_STATUS_OK) {
            return st;
        }
    }

    *header = next;
    return NVM_STATUS_OK;
}

nvm_status_t nvm_trace_log_read_latest(uint32_t newest_index_from_tail,
                                       nvm_trace_log_record_t* out) {
    nvm_area_info_t area;
    nvm_trace_log_header_t header;
    uint32_t available;
    uint32_t logical_index;
    uint32_t record_offset;
    nvm_status_t st;

    if (out == NULL) {
        return NVM_STATUS_INVALID_ARG;
    }

    st = nvm_trace_log_get_area(&area);
    if (st != NVM_STATUS_OK) {
        return st;
    }

    st = nvm_read(NVM_AREA_TRACE_LOG, 0U, &header, sizeof(header));
    if (st != NVM_STATUS_OK) {
        return st;
    }

    st = nvm_trace_log_validate_header(&header, &area, NULL);
    if (st != NVM_STATUS_OK) {
        return st;
    }

    available = header.total_records;
    if (available > header.record_capacity) {
        available = header.record_capacity;
    }
    if (newest_index_from_tail >= available) {
        return NVM_STATUS_NOT_FOUND;
    }

    logical_index = (header.write_index + header.record_capacity - 1U - newest_index_from_tail) % header.record_capacity;
    if (is_path(header.version)) {
        uint32_t j = logical_index % NVM_TRACE_PATH_GROUP;
        uint32_t offset = path_offset(logical_index);
        st = nvm_read(NVM_AREA_TRACE_LOG, offset, out, sizeof(*out));
        if (st != NVM_STATUS_OK) return st;
        if (out->seq != logical_index - j) return NVM_STATUS_INTEGRITY_ERROR;
        out->seq = logical_index;
        if (j != 0U) {
            path_update_t update;
            offset += sizeof(*out) + (j - 1U) * sizeof(update);
            st = nvm_read(NVM_AREA_TRACE_LOG, offset, &update, sizeof(update));
            if (st != NVM_STATUS_OK) return st;
            apply_update(out, &update);
        }
        return NVM_STATUS_OK;
    }
    record_offset =
        (uint32_t)sizeof(nvm_trace_log_header_t) + logical_index * (uint32_t)sizeof(nvm_trace_log_record_t);

    return nvm_read(NVM_AREA_TRACE_LOG, record_offset, out, sizeof(*out));
}
