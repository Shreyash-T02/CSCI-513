# Lease-lock protocol message (INTERFACES.md §2.2). Retries are app-level.
uint8 REQUEST=0
uint8 ACK=1
uint8 RELEASE=2
uint8 kind
int32 region
int32 from_id
int32 to_id            # -1 = broadcast (REQUEST, RELEASE); the requester for ACK
int64 epoch
float64 eta_enter      # REQUEST only; frozen for the epoch
float64 eta_exit       # REQUEST only
float64 stamp          # send time
