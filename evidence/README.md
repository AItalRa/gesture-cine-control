# Correspondence with DJI — original e-mails (.eml)

The originals were downloaded from Gmail (shivashambala@gmail.com) via "Show original → Download original" on 01.11.2026. The files have not been edited.

## Chronology (UTC)

| Time (UTC) | File | What it is |
|---|---|---|
| 2025-01-17 04:25:54 | `2025-01-17_0425Z_proposal_to_DJI.eml` | E-mail from Rafail Aital to support@dji.com and marketing@dji.com: "Suggestion for Improving DJI NEO 2" — gesture control, voice commands ("fly left/right/up"), wind resistance of 12 m/s, MIC 2, FPV, RC-RM330, camera. Local sending time 11:25:54 +0700. |
| 2025-01-17 04:26:21 | `2025-01-17_0426Z_DJI_autoreply_8786801.eml` | DJI Support auto-reply: request **#8786801** registered. Subject: "回复：[## 8786801 ##] Suggestion for Improving DJI NEO 2". |
| 2025-01-18 06:51:49 | `2025-01-18_0651Z_DJI_reply_8786801.eml` | DJI Support reply: thanks for the interest, no information about future products. |
| 2025-01-26 01:44:01 | `2025-01-26_0144Z_DJI_forwarded_to_engineers_8786801.eml` | DJI Technical Support (Dorothy), sent together with a satisfaction survey for ticket **#8786801** (subject "[DJI] How would you rate the support you received?", the survey link carries `ticketid=8786801`). States that the suggestion was passed to DJI's engineers and that the Development Team will review it as a possible case for the next firmware update or product enhancement. Local time of sending: 25.01.2025 17:44:01 PST. |

## Authenticity check (performed 01.11.2026)

- **On receipt (January 2025)** Gmail recorded for the DJI e-mails of 17 and 18 January: `dkim=pass header.i=@dji.com header.s=fnrlqfanj`, `spf=pass`, `dmarc=pass` (`Authentication-Results` header). For the e-mail of 26 January: `dkim=pass header.i=@dji.com header.s=1522905413783`, `spf=pass`, `dmarc=pass`, `arc=pass`.
- **Timestamp of the DJI signature** (`t=` in DKIM-Signature): auto-reply — 1737087983 = 2025-01-17 04:26:23 UTC; reply — 1737183111 = 2025-01-18 06:51:51 UTC. The 26 January e-mail has no `t=` tag; Google's ARC seal records 1737855844 = 2025-01-26 01:44:04 UTC.
- **Integrity of the body of the DJI e-mails:** the body hash (`bh=`) in the DJI signature matches the body of the file — the text was not changed after it was signed by the DJI server. Checked for all three DJI e-mails (re-checked for the 26 January e-mail on 01.11.2026).
- **A full re-verification of the signature today is not possible:** the keys `fnrlqfanj._domainkey.dji.com` and `1522905413783._domainkey.dji.com` have been removed from DNS (scheduled DJI key rotation). Verifying Google's ARC seal with dkimpy also fails today — probably for the same reason (key rotation); do not use it as an argument for or against.

## What these files prove and what they do NOT prove

- ✅ The dji.com signature confirms: on 17.01.2025 DJI received from shivashambala@gmail.com request #8786801 with the subject "Suggestion for Improving DJI NEO 2" and replied to it.
- ✅ The dji.com signature confirms: on 26.01.2025 DJI Technical Support wrote, in connection with ticket #8786801, that the suggestion had been passed to DJI's engineers for review by the Development Team.
- ⚠️ This does not show what DJI did with the suggestion afterwards.
- ⚠️ The text of the proposal (gestures, voice, etc.) is contained only in the author's sent e-mail; DJI's replies do not quote it, and the content is not certified by DJI's signature.
- To strengthen the evidence: DJI's ticketing system (Zoho Desk, ticket #8786801) stores the full text of the request — if needed, it can be officially requested from DJI.

This is a technical record, not a legal opinion.

## SHA-256

```
4149bbabeb680eb7b9d870a6d4157a54c8c693a5bc69dc32cf95a6d415e37309  2025-01-17_0425Z_proposal_to_DJI.eml
d9ae5bc294c668312cfc0541c700a763878330e1f075d4d5343d023c78a48604  2025-01-17_0426Z_DJI_autoreply_8786801.eml
0f0ca79536cbf21590ba35bed20b7241113aff7b327f1e79339766fdbd09dac0  2025-01-18_0651Z_DJI_reply_8786801.eml
008d66c023ee1c5c66d8f3ce9c172c27fcfa4cbd5d0c482049ea84fe05971ca0  2025-01-26_0144Z_DJI_forwarded_to_engineers_8786801.eml
```
