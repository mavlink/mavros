//
// libmavconn
// Copyright 2026 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//
/**
 * @brief TLS stream for wss:// links. Built only when OpenSSL is available.
 * @file tls.cpp
 *
 * @addtogroup mavconn
 * @{
 */

#include <array>
#include <memory>
#include <string>
#include <utility>

#include "mavconn/console_bridge_compat.hpp"
#include "mavconn/interface.hpp"
#include "stream.hpp"

#ifdef MAVCONN_HAVE_TLS
#include <asio/ssl.hpp>
#endif

namespace mavconn
{
namespace detail
{

#define PFX "mavconn: tls: "

#ifdef MAVCONN_HAVE_TLS

class TlsContext
{
public:
  TlsContext()
  : ctx(asio::ssl::context::tls)
  {}

  asio::ssl::context ctx;
  bool verify {true};
};

bool tls_supported()
{
  return true;
}

/**
 * One line about a certificate for the log: who it is, what key, until when,
 * and the SHA-256 fingerprint to compare with `openssl x509 -fingerprint -sha256`.
 * Nothing secret is in there.
 */
static std::string describe_cert(X509 * cert)
{
  if (!cert) {
    return "none";
  }

  std::string out;
  char name[256] = {};
  if (X509_NAME_get_text_by_NID(
      X509_get_subject_name(cert), NID_commonName, name, sizeof(name)) > 0)
  {
    out += std::string("CN=") + name;
  } else {
    out += "no CN";
  }

  if (EVP_PKEY * key = X509_get0_pubkey(cert)) {
    const char * type = OBJ_nid2sn(EVP_PKEY_base_id(key));
    out += std::string(", ") + (type ? type : "key") + " " + std::to_string(EVP_PKEY_bits(key));
  }

  if (BIO * bio = BIO_new(BIO_s_mem())) {
    char * data = nullptr;
    if (ASN1_TIME_print(bio, X509_get0_notAfter(cert))) {
      const long len = BIO_get_mem_data(bio, &data);  // NOLINT(runtime/int)
      out += ", until " + std::string(data, len);
    }
    BIO_free(bio);
  }

  unsigned char md[EVP_MAX_MD_SIZE];
  unsigned int md_len = 0;
  if (X509_digest(cert, EVP_sha256(), md, &md_len)) {
    static const char hex[] = "0123456789ABCDEF";
    out += ", sha256 ";
    for (unsigned int i = 0; i < md_len; i++) {
      if (i != 0) {
        out += ':';
      }
      out += hex[md[i] >> 4];
      out += hex[md[i] & 0x0f];
    }
  }

  return out;
}

std::shared_ptr<TlsContext> make_tls_context(bool server, const TlsConfig & config)
{
  namespace ssl = asio::ssl;

  auto tls = std::make_shared<TlsContext>();
  auto & ctx = tls->ctx;

  try {
    ctx.set_options(
      ssl::context::default_workarounds |
      ssl::context::no_sslv2 | ssl::context::no_sslv3 |
      ssl::context::no_tlsv1 | ssl::context::no_tlsv1_1);

    if (config.cert.empty() != config.key.empty()) {
      throw DeviceError("tls", "cert= and key= must be given together");
    }
    if (!config.cert.empty()) {
      // A key protected by a pass phrase fails to load here. Without that
      // OpenSSL would ask for it on the terminal and block the node.
      ctx.set_password_callback(
        [](size_t, ssl::context::password_purpose) {
          return std::string();
        });
      ctx.use_certificate_chain_file(config.cert);
      ctx.use_private_key_file(config.key, ssl::context::pem);

      CONSOLE_BRIDGE_logInform(
        PFX "%s certificate: %s", server ? "server" : "client",
        describe_cert(SSL_CTX_get0_certificate(ctx.native_handle())).c_str());
    }

    if (server) {
      if (config.cert.empty()) {
        throw DeviceError("tls", "server needs cert= and key=");
      }

      // Client certificates are asked for only on request (verify=peer),
      // a CA alone does not turn that on.
      if (config.verify_client) {
        if (config.ca.empty()) {
          throw DeviceError("tls", "verify=peer on a server needs ca=");
        }
        ctx.load_verify_file(config.ca);
        ctx.set_verify_mode(ssl::verify_peer | ssl::verify_fail_if_no_peer_cert);
      } else {
        if (!config.ca.empty()) {
          CONSOLE_BRIDGE_logWarn(
            PFX "ca= is not used by a server without verify=peer, "
            "clients are not asked for a certificate");
        }
        ctx.set_verify_mode(ssl::verify_none);
      }
    } else {
      tls->verify = config.verify;
      if (!config.verify) {
        CONSOLE_BRIDGE_logWarn(
          PFX "server certificate is NOT verified (verify=none), "
          "the connection can be intercepted");
        ctx.set_verify_mode(ssl::verify_none);
      } else {
        if (!config.ca.empty()) {
          ctx.load_verify_file(config.ca);
        } else {
          ctx.set_default_verify_paths();
        }
        ctx.set_verify_mode(ssl::verify_peer);
      }
    }
  } catch (asio::system_error & err) {
    // names the failing step, never the file contents
    throw DeviceError("tls", err);
  }

  return tls;
}

class TlsStream : public Stream
{
public:
  TlsStream(asio::io_context & io, std::shared_ptr<TlsContext> context_)
  : context(std::move(context_)),
    stream(io, context->ctx)
  {}

  asio::ip::tcp::socket & socket() override
  {
    return stream.next_layer();
  }

  void async_handshake(bool server, const std::string & host, IoCallback cb) override
  {
    namespace ssl = asio::ssl;

    if (!server) {
      // SNI is for names only
      asio::error_code addr_ec;
      asio::ip::make_address(host, addr_ec);
      if (addr_ec) {
        SSL_set_tlsext_host_name(stream.native_handle(), host.c_str());
      }

      if (context->verify) {
#if ASIO_VERSION >= 101600
        stream.set_verify_callback(ssl::host_name_verification(host));
#else
        stream.set_verify_callback(ssl::rfc2818_verification(host));
#endif
      }
    }

    auto self = shared_from_this();
    stream.async_handshake(
      server ? ssl::stream_base::server : ssl::stream_base::client,
      [self, this, cb](asio::error_code ec) {
        if (!ec) {
          // who is on the other side, to compare the fingerprint with
          X509 * peer = SSL_get_peer_certificate(stream.native_handle());
          if (peer) {
            CONSOLE_BRIDGE_logInform(PFX "peer certificate: %s", describe_cert(peer).c_str());
            X509_free(peer);
          }
        }
        cb(ec, 0);
      });
  }

  void async_read_some(asio::mutable_buffer buf, IoCallback cb) override
  {
    auto self = shared_from_this();
    stream.async_read_some(
      buf, [self, cb](asio::error_code ec, size_t bytes) {
        cb(ec, bytes);
      });
  }

  void async_write(std::array<asio::const_buffer, 2> bufs, IoCallback cb) override
  {
    auto self = shared_from_this();
    asio::async_write(
      stream, bufs, [self, cb](asio::error_code ec, size_t bytes) {
        cb(ec, bytes);
      });
  }

private:
  std::shared_ptr<TlsContext> context;
  asio::ssl::stream<asio::ip::tcp::socket> stream;
};

std::shared_ptr<Stream> make_tls_stream(
  asio::io_context & io, std::shared_ptr<TlsContext> context)
{
  return std::make_shared<TlsStream>(io, std::move(context));
}

#else  // MAVCONN_HAVE_TLS

class TlsContext {};

bool tls_supported()
{
  return false;
}

std::shared_ptr<TlsContext> make_tls_context(bool, const TlsConfig &)
{
  throw DeviceError("tls", "libmavconn is built without TLS support (OpenSSL not found)");
}

std::shared_ptr<Stream> make_tls_stream(asio::io_context &, std::shared_ptr<TlsContext>)
{
  throw DeviceError("tls", "libmavconn is built without TLS support (OpenSSL not found)");
}

#endif  // MAVCONN_HAVE_TLS

}  // namespace detail
}  // namespace mavconn
