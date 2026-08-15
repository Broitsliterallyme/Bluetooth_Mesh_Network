#ifndef MESH_CRYPTO_H
#define MESH_CRYPTO_H

#include <stdint.h>
#include "mesh_config.h"

/* AES-128-CTR over just the payload bytes - see the MESH_NET_KEY comment
 * in mesh_config.h for what this does and doesn't protect against.
 *
 * CTR mode is a stream cipher: ciphertext is exactly as long as
 * plaintext (no padding), and encrypt/decrypt are the literally the same
 * XOR-keystream operation. These two names exist for readability at the
 * call site only - mesh_crypto_encrypt_payload(mesh_crypto_encrypt_payload(x))
 * == x for the same (src_id, msg_id).
 *
 * The keystream is derived from (src_id, msg_id), which travel in the
 * cleartext header anyway, so no extra nonce bytes need to go on the
 * air. This is safe from keystream reuse as long as msg_id is never
 * reused by the same src_id under the same key - true here since
 * s_next_msg_id in mesh_tasks.c only increments and wraps at 65536,
 * which a class-project mesh will never transmit that many messages
 * before losing power/being reflashed with a new key anyway.
 *
 * in and out may be the same buffer (safe to encrypt/decrypt in place).
 */
void mesh_crypto_encrypt_payload(uint8_t src_id, uint16_t msg_id,
                                  const uint8_t *in, uint8_t len, uint8_t *out);
void mesh_crypto_decrypt_payload(uint8_t src_id, uint16_t msg_id,
                                  const uint8_t *in, uint8_t len, uint8_t *out);

#endif /* MESH_CRYPTO_H */
