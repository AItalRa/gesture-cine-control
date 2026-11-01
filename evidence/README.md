# Correspondence with DJI — original e-mails (.eml)

The originals were downloaded from Gmail (shivashambala@gmail.com) via "Show original → Download original" on 01.11.2026. The files have not been edited.

## Chronology (UTC)

| Time (UTC) | File | What it is |
|---|---|---|
| 2025-01-17 04:25:54 | `2025-01-17_0425Z_proposal_to_DJI.eml` | E-mail from Rafail Aital to support@dji.com and marketing@dji.com: "Suggestion for Improving DJI NEO 2" — gesture control, voice commands ("fly left/right/up"), wind resistance of 12 m/s, MIC 2, FPV, RC-RM330, camera. Local sending time 11:25:54 +0700. |
| 2025-01-17 04:26:21 | `2025-01-17_0426Z_DJI_autoreply_8786801.eml` | DJI Support auto-reply: request **#8786801** registered. Subject: "回复：[## 8786801 ##] Suggestion for Improving DJI NEO 2". |
| 2025-01-18 06:51:49 | `2025-01-18_0651Z_DJI_reply_8786801.eml` | DJI Support reply: thanks for the interest, no information about future products. |

## Authenticity check (performed 01.11.2026)

- **On receipt (January 2025)** Gmail recorded for both DJI e-mails: `dkim=pass header.i=@dji.com header.s=fnrlqfanj`, `spf=pass`, `dmarc=pass` (`Authentication-Results` header).
- **Timestamp of the DJI signature** (`t=` in DKIM-Signature): auto-reply — 1737087983 = 2025-01-17 04:26:23 UTC; reply — 1737183111 = 2025-01-18 06:51:51 UTC.
- **Integrity of the body of the DJI e-mails:** the body hash (`bh=`) in the DJI signature matches the body of the file — the text was not changed after it was signed by the DJI server.
- **A full re-verification of the signature today is not possible:** the key `fnrlqfanj._domainkey.dji.com` has been removed from DNS (scheduled DJI key rotation). Verifying Google's ARC seal with dkimpy also fails today — probably for the same reason (key rotation); do not use it as an argument for or against.

## What these files prove and what they do NOT prove

- ✅ The dji.com signature confirms: on 17.01.2025 DJI received from shivashambala@gmail.com request #8786801 with the subject "Suggestion for Improving DJI NEO 2" and replied to it.
- ⚠️ The text of the proposal (gestures, voice, etc.) is contained only in the author's sent e-mail; DJI's replies do not quote it, and the content is not certified by DJI's signature.
- To strengthen the evidence: DJI's ticketing system (Zoho Desk, ticket #8786801) stores the full text of the request — if needed, it can be officially requested from DJI.

This is a technical record, not a legal opinion.

## SHA-256

```
4149bbabeb680eb7b9d870a6d4157a54c8c693a5bc69dc32cf95a6d415e37309  2025-01-17_0425Z_proposal_to_DJI.eml
d9ae5bc294c668312cfc0541c700a763878330e1f075d4d5343d023c78a48604  2025-01-17_0426Z_DJI_autoreply_8786801.eml
0f0ca79536cbf21590ba35bed20b7241113aff7b327f1e79339766fdbd09dac0  2025-01-18_0651Z_DJI_reply_8786801.eml
```
