#include <string.h>
#include "mbedtls/aes.h"

#include "mesh_crypto.h"

/* Placeholder network key - see MESH_NET_KEY in mesh_config.h. Every
 * board is flashed with the same key (identical-firmware design), so
 * this is a shared secret keeping OUTSIDE listeners out, not a way to
 * hide payloads from other nodes in your own mesh. */
static const uint8_t s_net_key[MESH_NET_KEY_LEN] = MESH_NET_KEY;

static void ctr_process(uint8_t src_id, uint16_t msg_id,
                         const uint8_t *in, uint8_t len, uint8_t *out)
{
    mbedtls_aes_context aes;
    mbedtls_aes_init(&aes);
    /* setkey_enc is correct here even though we're using CTR to
     * "decrypt" - CTR always runs the block cipher in the encrypt
     * direction to produce keystream, for both directions. */
    mbedtls_aes_setkey_enc(&aes, s_net_key, 128);

    /* 16-byte counter block: [src_id][msg_id LE][zeros...]. Deterministic
     * per (src_id, msg_id) pair, never transmitted - the receiver
     * reconstructs it from the cleartext header fields it already has. */
    uint8_t nonce_counter[16] = { 0 };
    nonce_counter[0] = src_id;
    nonce_counter[1] = (uint8_t)(msg_id & 0xFF);
    nonce_counter[2] = (uint8_t)((msg_id >> 8) & 0xFF);

    uint8_t stream_block[16] = { 0 };
    size_t  nc_off = 0;
    mbedtls_aes_crypt_ctr(&aes, len, &nc_off, nonce_counter, stream_block, in, out);

    mbedtls_aes_free(&aes);
}

void mesh_crypto_encrypt_payload(uint8_t src_id, uint16_t msg_id,
                                  const uint8_t *in, uint8_t len, uint8_t *out)
{
    ctr_process(src_id, msg_id, in, len, out);
}

void mesh_crypto_decrypt_payload(uint8_t src_id, uint16_t msg_id,
                                  const uint8_t *in, uint8_t len, uint8_t *out)
{
    ctr_process(src_id, msg_id, in, len, out);
}
