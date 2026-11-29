#ifndef LINGTU_ZENOH_BUS_H
#define LINGTU_ZENOH_BUS_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LT_ZBUS_OK 0
#define LT_ZBUS_ERR_INVALID_ARG -1
#define LT_ZBUS_ERR_TRANSPORT -2
#define LT_ZBUS_ERR_TIMEOUT -3
#define LT_ZBUS_ERR_NO_DATA -4

typedef struct LtZbusSession LtZbusSession;
typedef struct LtZbusPublisher LtZbusPublisher;
typedef struct LtZbusSubscriber LtZbusSubscriber;
typedef struct LtZbusQueryable LtZbusQueryable;
typedef struct LtZbusQuerier LtZbusQuerier;
typedef struct LtZbusLivelinessToken LtZbusLivelinessToken;
typedef struct LtZbusSample LtZbusSample;
typedef struct LtZbusShmBuf LtZbusShmBuf;

typedef struct LtZbusOwnedBytes {
  uint8_t* data;
  size_t len;
  size_t cap;
} LtZbusOwnedBytes;

typedef struct LtZbusPubStats {
  uint64_t published;
  uint64_t shm_published;
  uint64_t heap_fallback;
  uint64_t shm_alloc_failed;
} LtZbusPubStats;

typedef struct LtZbusSubStats {
  uint64_t received;
  uint64_t dropped;
  uint64_t shm_received;
  uint64_t net_received;
  uint64_t last_latency_ns;
} LtZbusSubStats;

/* Queryable callback: fills *reply_out (allocated with lt_zbus_bytes_alloc) and returns LT_ZBUS_OK. */
typedef int32_t (*LtZbusQueryHandler)(
    const char* key_expr,
    size_t key_len,
    const uint8_t* payload,
    size_t payload_len,
    LtZbusOwnedBytes* reply_out,
    void* user_data);

const char* lt_zbus_last_error(void);

LtZbusOwnedBytes lt_zbus_bytes_alloc(const uint8_t* data, size_t len);
void lt_zbus_bytes_free(LtZbusOwnedBytes bytes);

/* Open a Zenoh session scoped to domain_id. config_json may be NULL or empty. */
LtZbusSession* lt_zbus_session_open(int32_t domain_id, const char* config_json);
void lt_zbus_session_close(LtZbusSession* session);
int32_t lt_zbus_session_domain_id(const LtZbusSession* session);
uint8_t lt_zbus_session_shm_enabled(const LtZbusSession* session);

/* Publishers (key_expr is the logical/wire key like "rt/nav/cmd_vel", auto-scoped by domain_id). */
LtZbusPublisher* lt_zbus_publisher_create(
    LtZbusSession* session,
    const char* key_expr,
    uint32_t qos_profile);
int32_t lt_zbus_publisher_publish(
    LtZbusPublisher* publisher,
    const uint8_t* payload,
    size_t payload_len);
int32_t lt_zbus_publisher_publish_ts(
    LtZbusPublisher* publisher,
    const uint8_t* payload,
    size_t payload_len,
    uint64_t source_ts_ns);
uint32_t lt_zbus_publisher_matched_subscribers(const LtZbusPublisher* publisher);
int32_t lt_zbus_publisher_stats(const LtZbusPublisher* publisher, LtZbusPubStats* out_stats);
/* Zero-copy SHM send: alloc returns NULL when SHM disabled, len < 4 KiB, or pool exhausted. */
LtZbusShmBuf* lt_zbus_publisher_alloc_shm(LtZbusPublisher* publisher, size_t len);
uint8_t* lt_zbus_shm_buf_data(LtZbusShmBuf* buf);
size_t lt_zbus_shm_buf_len(const LtZbusShmBuf* buf);
/* Always consumes buf, even on error. */
int32_t lt_zbus_publisher_publish_shm(
    LtZbusPublisher* publisher,
    LtZbusShmBuf* buf,
    uint64_t source_ts_ns);
void lt_zbus_shm_buf_free(LtZbusShmBuf* buf);
void lt_zbus_publisher_destroy(LtZbusPublisher* publisher);

/* Subscribers (ring-buffered KEEP_LAST(history); TRANSIENT_LOCAL late-joiner cache auto-enabled). */
LtZbusSubscriber* lt_zbus_subscriber_create(
    LtZbusSession* session,
    const char* key_expr,
    uint32_t qos_profile);
/* Pops oldest sample; returns LT_ZBUS_OK with data, LT_ZBUS_ERR_NO_DATA when empty. */
int32_t lt_zbus_subscriber_take(
    LtZbusSubscriber* subscriber,
    LtZbusOwnedBytes* out_payload,
    uint64_t* out_recv_ns);
int32_t lt_zbus_subscriber_take_meta(
    LtZbusSubscriber* subscriber,
    LtZbusOwnedBytes* out_payload,
    uint64_t* out_recv_ns,
    uint64_t* out_source_ns);
/* Blocks up to timeout_ms waiting for a sample; returns LT_ZBUS_OK or LT_ZBUS_ERR_TIMEOUT. */
int32_t lt_zbus_subscriber_wait_take(
    LtZbusSubscriber* subscriber,
    uint64_t timeout_ms,
    LtZbusOwnedBytes* out_payload,
    uint64_t* out_recv_ns);
int32_t lt_zbus_subscriber_wait_take_meta(
    LtZbusSubscriber* subscriber,
    uint64_t timeout_ms,
    LtZbusOwnedBytes* out_payload,
    uint64_t* out_recv_ns,
    uint64_t* out_source_ns);
size_t lt_zbus_subscriber_pending(const LtZbusSubscriber* subscriber);
uint32_t lt_zbus_subscriber_matched_publishers(const LtZbusSubscriber* subscriber);
int32_t lt_zbus_subscriber_stats(const LtZbusSubscriber* subscriber, LtZbusSubStats* out_stats);
/* Zero-copy borrowed SHM/ZBytes sample API; release with lt_zbus_sample_free. */
int32_t lt_zbus_subscriber_take_sample(
    LtZbusSubscriber* subscriber,
    LtZbusSample** out_sample);
int32_t lt_zbus_subscriber_wait_take_sample(
    LtZbusSubscriber* subscriber,
    uint64_t timeout_ms,
    LtZbusSample** out_sample);
const uint8_t* lt_zbus_sample_data(const LtZbusSample* sample);
size_t lt_zbus_sample_len(const LtZbusSample* sample);
uint64_t lt_zbus_sample_recv_ns(const LtZbusSample* sample);
uint64_t lt_zbus_sample_source_ns(const LtZbusSample* sample);
uint8_t lt_zbus_sample_is_shm(const LtZbusSample* sample);
void lt_zbus_sample_free(LtZbusSample* sample);
void lt_zbus_subscriber_destroy(LtZbusSubscriber* subscriber);

/* Request/Reply (Zenoh Queryable + Get). */
LtZbusQueryable* lt_zbus_queryable_create(
    LtZbusSession* session,
    const char* key_expr,
    LtZbusQueryHandler handler,
    void* user_data);
void lt_zbus_queryable_destroy(LtZbusQueryable* queryable);

int32_t lt_zbus_get(
    LtZbusSession* session,
    const char* key_expr,
    const uint8_t* payload,
    size_t payload_len,
    uint64_t timeout_ms,
    LtZbusOwnedBytes* out_reply);

LtZbusQuerier* lt_zbus_querier_create(
    LtZbusSession* session,
    const char* key_expr,
    uint64_t timeout_ms);
int32_t lt_zbus_querier_get(
    LtZbusQuerier* querier,
    const uint8_t* payload,
    size_t payload_len,
    LtZbusOwnedBytes* out_reply);
uint8_t lt_zbus_querier_matching(const LtZbusQuerier* querier);
void lt_zbus_querier_destroy(LtZbusQuerier* querier);

/* Service liveliness tokens (auto-revoked on process exit/crash). */
LtZbusLivelinessToken* lt_zbus_liveliness_declare(
    LtZbusSession* session,
    const char* key_expr);
void lt_zbus_liveliness_destroy(LtZbusLivelinessToken* token);
/* Writes UTF-8 JSON array of matching logical key suffixes into *out_json. */
int32_t lt_zbus_liveliness_get(
    LtZbusSession* session,
    const char* key_expr,
    uint64_t timeout_ms,
    LtZbusOwnedBytes* out_json);

#ifdef __cplusplus
}
#endif

#endif /* LINGTU_ZENOH_BUS_H */
