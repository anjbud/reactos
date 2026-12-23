/*
 * PROJECT:     ReactOS UDF File System Driver
 * LICENSE:     GPL-2.0-or-later (https://spdx.org/licenses/GPL-2.0-or-later)
 * PURPOSE:     Copy-on-write checkpoints for the UDF 2.50 metadata partition
 * COPYRIGHT:   Copyright 2026 Fuad Amin Ishtiak
 */

#include "udffs.h"

#define UDF_BUG_CHECK_ID UDF_FILE_UDF_INFO

/* Locking: Vcb->CowResource is taken shared for metadata reads and
 * exclusive for metadata writes, checkpoints and start/stop. It is always
 * the innermost lock: it is taken inside the sector I/O layer, so nothing
 * else may be acquired while it is held. BitMapResource1, when needed, is
 * taken before it or after it is released.
 *
 * Vcb->CowEntryResource keeps a checkpoint out while a file entry is written
 * in parts (UDFCowBeginEntry). A checkpoint takes it exclusive before
 * CowResource and never waits for BitMapResource1 while it holds it.
 *
 * Vcb->MetadataGrowResource comes after a file's resources and before those
 * three. Copy-on-write goes off, and on again after the metadata area grew,
 * with it held exclusive, so Vcb->Cow stays what it is for whoever holds it
 * shared. */

static VOID
CowLock(PVCB Vcb, BOOLEAN Exclusive)
{
    KeEnterCriticalRegion();
    if (Exclusive)
        ExAcquireResourceExclusiveLite(&Vcb->CowResource, TRUE);
    else
        ExAcquireResourceSharedLite(&Vcb->CowResource, TRUE);
}

static VOID
CowUnlock(PVCB Vcb)
{
    ExReleaseResourceLite(&Vcb->CowResource);
    KeLeaveCriticalRegion();
}

static __inline BOOLEAN
CowStale(PUDF_COW Cow, uint32 Unit)
{
    return (Cow->Stale[Unit >> 3] >> (Unit & 7)) & 1;
}

/* Metadata block reached through home address Lba, or LBA_OUT_OF_EXTENT.
 * RunEnd receives the home address just past the containing extent. */
static uint32
CowHomeToLbn(PUDF_COW Cow, uint32 Lba, uint32 *RunEnd, BOOLEAN *Mirror)
{
    uint32 i;

    for (i = 0; i < Cow->MainRuns; i++)
    {
        PUDF_COW_RUN r = &Cow->Main[i];
        if (Lba >= r->Lba[0] && Lba - r->Lba[0] < r->Blocks)
        {
            *RunEnd = r->Lba[0] + r->Blocks;
            *Mirror = FALSE;
            return r->Lbn + (Lba - r->Lba[0]);
        }
    }
    for (i = 0; Cow->Duplicated && i < Cow->MirrorRuns; i++)
    {
        PUDF_COW_RUN r = &Cow->Mirror[i];
        if (Lba >= r->Lba[0] && Lba - r->Lba[0] < r->Blocks)
        {
            *RunEnd = r->Lba[0] + r->Blocks;
            *Mirror = TRUE;
            return r->Lbn + (Lba - r->Lba[0]);
        }
    }
    return LBA_OUT_OF_EXTENT;
}

/* Physical address of metadata block Lbn in Region; Avail receives the
 * blocks left in that extent. */
static uint32
CowLbnToPhys(PUDF_COW Cow, BOOLEAN Mirror, uint8 Region, uint32 Lbn, uint32 *Avail)
{
    PUDF_COW_RUN runs = (Mirror && Cow->Duplicated) ? Cow->Mirror : Cow->Main;
    uint32 count = (Mirror && Cow->Duplicated) ? Cow->MirrorRuns : Cow->MainRuns;
    uint32 i;

    for (i = 0; i < count; i++)
    {
        if (Lbn >= runs[i].Lbn && Lbn - runs[i].Lbn < runs[i].Blocks)
        {
            *Avail = runs[i].Blocks - (Lbn - runs[i].Lbn);
            return runs[i].Lba[Region] + (Lbn - runs[i].Lbn);
        }
    }
    *Avail = 0;
    return LBA_OUT_OF_EXTENT;
}

static BOOLEAN
CowInRuns(PUDF_COW Cow, uint32 Lba)
{
    uint32 i, r;

    for (i = 0; i < Cow->MainRuns; i++)
        for (r = 0; r < 2; r++)
            if (Lba >= Cow->Main[i].Lba[r] && Lba - Cow->Main[i].Lba[r] < Cow->Main[i].Blocks)
                return TRUE;
    for (i = 0; Cow->Duplicated && i < Cow->MirrorRuns; i++)
        for (r = 0; r < 2; r++)
            if (Lba >= Cow->Mirror[i].Lba[r] && Lba - Cow->Mirror[i].Lba[r] < Cow->Mirror[i].Blocks)
                return TRUE;
    return FALSE;
}

static NTSTATUS
CowRaw(PIRP_CONTEXT IrpContext, PVCB Vcb, uint32 Lba, uint32 Blocks, PVOID Buffer, BOOLEAN Write)
{
    return UDFReadWriteSectorsDirect(IrpContext,
                                     Vcb,
                                     ((LONGLONG)Lba) << Vcb->SectorShift,
                                     Blocks << Vcb->SectorShift,
                                     Buffer,
                                     Write);
}

/* Read or write metadata blocks [Lbn, Lbn + Count) in one region. */
static NTSTATUS
CowRegionIo(PIRP_CONTEXT IrpContext,
            PVCB Vcb,
            PUDF_COW Cow,
            BOOLEAN Mirror,
            uint8 Region,
            uint32 Lbn,
            uint32 Count,
            int8 *Buffer,
            BOOLEAN Write)
{
    NTSTATUS status;
    uint32 lba, avail, n;

    while (Count)
    {
        lba = CowLbnToPhys(Cow, Mirror, Region, Lbn, &avail);
        if (lba == LBA_OUT_OF_EXTENT)
            return STATUS_FILE_CORRUPT_ERROR;
        n = min(avail, Count);
        status = CowRaw(IrpContext, Vcb, lba, n, Buffer, Write);
        if (!NT_SUCCESS(status))
            return status;
        Lbn += n;
        Count -= n;
        Buffer += ((SIZE_T)n) << Vcb->SectorShift;
    }
    return STATUS_SUCCESS;
}

static uint32
CowUnitCount(PUDF_COW Cow, uint32 Unit)
{
    uint32 first = Unit * Cow->UnitBlocks;
    return min(Cow->UnitBlocks, Cow->MetadataBlocks - first);
}

static NTSTATUS
CowLoadUnit(PIRP_CONTEXT IrpContext, PVCB Vcb, PUDF_COW Cow, uint32 Unit, int8 *Buffer)
{
    RtlZeroMemory(Buffer, Cow->UnitBytes);
    return CowRegionIo(IrpContext,
                       Vcb,
                       Cow,
                       FALSE,
                       Cow->Region,
                       Unit * Cow->UnitBlocks,
                       CowUnitCount(Cow, Unit),
                       Buffer,
                       FALSE);
}

/* Write one unit image to Region, main copy and (if separate) mirror. */
static NTSTATUS
CowStoreUnit(PIRP_CONTEXT IrpContext,
             PVCB Vcb,
             PUDF_COW Cow,
             uint32 Unit,
             uint8 Region,
             int8 *Buffer)
{
    uint32 first = Unit * Cow->UnitBlocks, count = CowUnitCount(Cow, Unit);
    NTSTATUS status;

    status = CowRegionIo(IrpContext, Vcb, Cow, FALSE, Region, first, count, Buffer, TRUE);
    if (NT_SUCCESS(status) && Cow->Duplicated)
        status = CowRegionIo(IrpContext, Vcb, Cow, TRUE, Region, first, count, Buffer, TRUE);
    return status;
}

/* Rewrite a Metadata (Mirror) File entry so its allocation descriptors
 * point to Region. One sector: this is the commit. */
static NTSTATUS
CowWriteFe(PIRP_CONTEXT IrpContext,
           PVCB Vcb,
           PUDF_FILE_INFO FileInfo,
           PUDF_COW_RUN Runs,
           uint32 Count,
           uint8 Region)
{
    PUDF_DATALOC_INFO dloc = FileInfo->Dloc;
    uint32 feLen = dloc->FileEntryLen, lba = dloc->FELoc.Mapping[0].extLocation;
    uint32 physRef = Vcb->MetadataPhysRef, adSize, i;
    uint16 allocMode = ((PFILE_ENTRY)dloc->FileEntry)->icbTag.flags & ICB_FLAG_ALLOC_MASK;
    int8 *sector;
    int8 *ad;
    NTSTATUS status;

    adSize = allocMode == ICB_FLAG_AD_SHORT ? sizeof(SHORT_AD) : sizeof(LONG_AD);
    if (feLen + Count * adSize > Vcb->SectorSize)
        return STATUS_FILE_CORRUPT_ERROR;
    sector = (int8 *)MyAllocatePool__(NonPagedPool, Vcb->SectorSize);
    if (!sector)
        return STATUS_INSUFFICIENT_RESOURCES;
    RtlZeroMemory(sector, Vcb->SectorSize);
    RtlCopyMemory(sector, dloc->FileEntry, feLen);
    ad = sector + feLen;
    for (i = 0; i < Count; i++, ad += adSize)
    {
        uint32 pos = UDFPhysLbaToPart(Vcb, physRef, Runs[i].Lba[Region]);
        if (allocMode == ICB_FLAG_AD_SHORT)
        {
            PSHORT_AD s = (PSHORT_AD)ad;
            s->extLength = Runs[i].Blocks << Vcb->SectorShift;
            s->extPosition = pos;
        }
        else
        {
            PLONG_AD l = (PLONG_AD)ad;
            l->extLength = Runs[i].Blocks << Vcb->SectorShift;
            l->extLocation.logicalBlockNum = pos;
            l->extLocation.partitionReferenceNum = (uint16)physRef;
        }
    }
    if (dloc->FileEntry->tagIdent == TID_FILE_ENTRY)
        ((PFILE_ENTRY)sector)->lengthAllocDescs = Count * adSize;
    else
        ((PEXTENDED_FILE_ENTRY)sector)->lengthAllocDescs = Count * adSize;
    UDFSetUpTag(Vcb,
                (tag *)sector,
                (uint16)(feLen + Count * adSize),
                UDFPhysLbaToPart(Vcb, physRef, lba),
                0);
    status = CowRaw(IrpContext, Vcb, lba, 1, sector, TRUE);
    MyFreePool__(sector);
    return status;
}

/* Point both Metadata File entries to Region. */
static NTSTATUS
CowCommit(PIRP_CONTEXT IrpContext, PVCB Vcb, PUDF_COW Cow, uint8 Region)
{
    NTSTATUS status;

    status = UDFBarrierFlushDevice(Vcb->TargetDeviceObject);
    if (!NT_SUCCESS(status))
        return status;
    status = CowWriteFe(IrpContext, Vcb, Vcb->MetadataFileInfo, Cow->Main, Cow->MainRuns, Region);
    if (!NT_SUCCESS(status))
        return status;
    status = UDFBarrierFlushDevice(Vcb->TargetDeviceObject);
    if (!NT_SUCCESS(status))
        return status;
    /* From here the main copy is committed; a failed mirror update leaves
     * the mirror one checkpoint behind, which the main copy overrides. */
    Cow->Region = Region;
    status = Cow->Duplicated ? CowWriteFe(IrpContext,
                                          Vcb,
                                          Vcb->MetadataMirrorFileInfo,
                                          Cow->Mirror,
                                          Cow->MirrorRuns,
                                          Region)
                             : CowWriteFe(IrpContext,
                                          Vcb,
                                          Vcb->MetadataMirrorFileInfo,
                                          Cow->Main,
                                          Cow->MainRuns,
                                          Region);
    if (NT_SUCCESS(status))
        status = UDFBarrierFlushDevice(Vcb->TargetDeviceObject);
    if (!NT_SUCCESS(status))
        Vcb->VcbState |= VCB_STATE_VOLUME_READ_ONLY;
    return status;
}

/*
 * Sector I/O hook. Returns FALSE when the request does not touch the
 * metadata area, so the caller handles it as before.
 */
BOOLEAN
UDFCowIo(IN PIRP_CONTEXT IrpContext,
         IN PVCB Vcb,
         IN LONGLONG StartingOffset,
         IN ULONG ByteCount,
         IN PVOID Buffer,
         IN BOOLEAN IsWrite,
         OUT NTSTATUS *Status)
{
    PUDF_COW cow;
    NTSTATUS status = STATUS_SUCCESS;
    uint32 lba, count, i, n, lbn, unit, offset, runEnd, end, dummy;
    BOOLEAN mirror, touches = FALSE, kick;
    int8 *p;

    if (!Vcb->Cow || ((StartingOffset | ByteCount) & (Vcb->SectorSize - 1)) || !ByteCount)
        return FALSE;
    lba = (uint32)(StartingOffset >> Vcb->SectorShift);
    count = ByteCount >> Vcb->SectorShift;

    CowLock(Vcb, IsWrite);
    cow = Vcb->Cow;
    if (cow)
    {
        for (i = 0; i < count && !touches; i++)
            touches = CowHomeToLbn(cow, lba + i, &runEnd, &mirror) != LBA_OUT_OF_EXTENT;
    }
    if (!touches)
    {
        CowUnlock(Vcb);
        return FALSE;
    }

    for (i = 0; i < count && NT_SUCCESS(status); i += n)
    {
        p = (int8 *)Buffer + (((SIZE_T)i) << Vcb->SectorShift);
        lbn = CowHomeToLbn(cow, lba + i, &runEnd, &mirror);
        if (lbn == LBA_OUT_OF_EXTENT)
        {
            for (n = 1; i + n < count &&
                        CowHomeToLbn(cow, lba + i + n, &dummy, &mirror) == LBA_OUT_OF_EXTENT;
                 n++)
                ;
            status = CowRaw(IrpContext, Vcb, lba + i, n, p, IsWrite);
            continue;
        }
        unit = lbn / cow->UnitBlocks;
        offset = lbn % cow->UnitBlocks;
        end = min(cow->UnitBlocks - offset, runEnd - (lba + i));
        end = min(end, count - i);
        n = min(end, cow->MetadataBlocks - lbn);
        if (!n)
        {
            status = STATUS_FILE_CORRUPT_ERROR;
            break;
        }
        if (IsWrite)
        {
            if (!cow->Buffer[unit])
            {
                int8 *image = (int8 *)MyAllocatePool__(NonPagedPool, cow->UnitBytes);
                if (!image)
                {
                    status = STATUS_INSUFFICIENT_RESOURCES;
                    break;
                }
                if (offset || n != CowUnitCount(cow, unit))
                    status = CowLoadUnit(IrpContext, Vcb, cow, unit, image);
                else
                    RtlZeroMemory(image, cow->UnitBytes);
                if (!NT_SUCCESS(status))
                {
                    MyFreePool__(image);
                    break;
                }
                cow->Buffer[unit] = image;
                cow->DirtyUnits++;
            }
            RtlCopyMemory(cow->Buffer[unit] + (((SIZE_T)offset) << Vcb->SectorShift),
                          p,
                          ((SIZE_T)n) << Vcb->SectorShift);
        }
        else if (cow->Buffer[unit])
        {
            RtlCopyMemory(p,
                          cow->Buffer[unit] + (((SIZE_T)offset) << Vcb->SectorShift),
                          ((SIZE_T)n) << Vcb->SectorShift);
        }
        else
        {
            status = CowRegionIo(IrpContext, Vcb, cow, mirror, cow->Region, lbn, n, p, FALSE);
        }
    }

    kick = IsWrite && (cow->DirtyUnits >= UDF_COW_DIRTY_KICK ||
                       (IrpContext && FlagOn(IrpContext->Flags, IRP_CONTEXT_FLAG_WRITE_THROUGH)));
    if (kick)
        KeSetEvent(&cow->Wake, IO_NO_INCREMENT, FALSE);
    CowUnlock(Vcb);
    *Status = status;
    return TRUE;
}

/* Called with BitMapResource1 held from the core free routine. Keeps the
 * blocks allocated until a checkpoint no longer refers to them. */
BOOLEAN
UDFCowDeferFree(IN PVCB Vcb, IN PEXTENT_MAP Map)
{
    PUDF_COW cow = Vcb->Cow;
    PUDF_COW_FREE node;
    uint32 n;

    if (!cow || cow->ApplyThread == PsGetCurrentThread())
        return FALSE;
    for (n = 0; Map[n].extLength & UDF_EXTENT_LENGTH_MASK; n++)
        ;
    if (!n)
        return TRUE;
    node = (PUDF_COW_FREE)MyAllocatePool__(NonPagedPool,
                                           sizeof(UDF_COW_FREE) + n * sizeof(EXTENT_MAP));
    if (!node)
        return FALSE;
    RtlCopyMemory(node->Map, Map, (n + 1) * sizeof(EXTENT_MAP));
    node->Map[n].extLength = 0;
    node->Map[n].extLocation = 0;
    node->Next = cow->Pending;
    cow->Pending = node;
    return TRUE;
}

#define UDF_COW_TRIM_RANGES 256

typedef struct _UDF_COW_TRIM
{
    DEVICE_MANAGE_DATA_SET_ATTRIBUTES Header;
    DEVICE_DATA_SET_RANGE Ranges[UDF_COW_TRIM_RANGES];
} UDF_COW_TRIM, *PUDF_COW_TRIM;

static VOID
CowTrim(PVCB Vcb, PUDF_COW Cow, PUDF_COW_FREE List)
{
    PUDF_COW_TRIM request;
    PUDF_COW_FREE node;
    uint32 count = 0, i, lba, len;
    NTSTATUS status;
    IO_STATUS_BLOCK iosb;

    if (Cow->TrimUnsupported || !List)
        return;
    request = (PUDF_COW_TRIM)MyAllocatePool__(NonPagedPool, sizeof(UDF_COW_TRIM));
    if (!request)
        return;
    for (node = List; node; node = node->Next)
    {
        for (i = 0; node->Map[i].extLength & UDF_EXTENT_LENGTH_MASK; i++)
        {
            if ((node->Map[i].extLength >> 30) == EXTENT_NOT_RECORDED_NOT_ALLOCATED)
                continue;
            lba = node->Map[i].extLocation;
            len = (node->Map[i].extLength & UDF_EXTENT_LENGTH_MASK) >> Vcb->SectorShift;
            /* Freed metadata blocks share the metadata area; only data
             * blocks outside it are handed back to the device. */
            if (!len || CowInRuns(Cow, lba) || CowInRuns(Cow, lba + len - 1))
                continue;
            if (count == UDF_COW_TRIM_RANGES)
                break;
            request->Ranges[count].StartingOffset = ((LONGLONG)lba) << Vcb->SectorShift;
            request->Ranges[count].LengthInBytes = ((ULONGLONG)len) << Vcb->SectorShift;
            count++;
        }
    }
    if (count)
    {
        RtlZeroMemory(&request->Header, sizeof(request->Header));
        request->Header.Size = sizeof(request->Header);
        request->Header.Action = DeviceDsmAction_Trim;
        request->Header.DataSetRangesOffset = FIELD_OFFSET(UDF_COW_TRIM, Ranges);
        request->Header.DataSetRangesLength = count * sizeof(DEVICE_DATA_SET_RANGE);
        status = UDFPerformDevIoCtrl(IOCTL_STORAGE_MANAGE_DATA_SET_ATTRIBUTES,
                                     Vcb->TargetDeviceObject,
                                     request,
                                     request->Header.DataSetRangesOffset +
                                         request->Header.DataSetRangesLength,
                                     NULL,
                                     0,
                                     TRUE,
                                     &iosb);
        if (status == STATUS_INVALID_DEVICE_REQUEST || status == STATUS_NOT_SUPPORTED ||
            status == STATUS_NOT_IMPLEMENTED || status == STATUS_INVALID_PARAMETER)
            Cow->TrimUnsupported = TRUE;
    }
    MyFreePool__(request);
}

static VOID
CowFreeList(PUDF_COW_FREE List)
{
    while (List)
    {
        PUDF_COW_FREE next = List->Next;
        MyFreePool__(List);
        List = next;
    }
}

static VOID
CowApplyFrees(PVCB Vcb, PUDF_COW Cow, PUDF_COW_FREE List)
{
    PUDF_COW_FREE node;

    if (!List)
        return;
    UDFAcquireResourceExclusive(&(Vcb->BitMapResource1), TRUE);
    if (Cow)
        Cow->ApplyThread = PsGetCurrentThread();
    for (node = List; node; node = node->Next)
        UDFMarkSpaceAsXXXNoProtect(Vcb, 0, node->Map, AS_DISCARDED);
    if (Cow)
        Cow->ApplyThread = NULL;
    UDFReleaseResource(&(Vcb->BitMapResource1));
    if (Cow)
        CowTrim(Vcb, Cow, List);
    CowFreeList(List);
}

static PUDF_COW_FREE
CowJoin(PUDF_COW_FREE A, PUDF_COW_FREE B)
{
    PUDF_COW_FREE tail = A;
    if (!A)
        return B;
    while (tail->Next)
        tail = tail->Next;
    tail->Next = B;
    return A;
}

static NTSTATUS
CowPrepareAlt(PIRP_CONTEXT IrpContext, PVCB Vcb, PUDF_COW Cow);

/* Write all changed units to the other region and switch to it. */
static NTSTATUS
CowCheckpointLocked(PIRP_CONTEXT IrpContext, PVCB Vcb, PUDF_COW Cow)
{
    uint8 target = Cow->Region ^ 1;
    int8 *scratch;
    uint32 u;
    NTSTATUS status = STATUS_SUCCESS;

    if (!Cow->DirtyUnits)
        return STATUS_SUCCESS;
    if (FlagOn(Vcb->VcbState, VCB_STATE_VOLUME_READ_ONLY | UDF_VCB_FLAGS_DEAD))
        return STATUS_MEDIA_WRITE_PROTECTED;
    if (!Cow->AltOnDisk)
    {
        status = CowPrepareAlt(IrpContext, Vcb, Cow);
        if (!NT_SUCCESS(status))
            return status;
    }
    scratch = (int8 *)MyAllocatePool__(NonPagedPool, Cow->UnitBytes);
    if (!scratch)
        return STATUS_INSUFFICIENT_RESOURCES;
    for (u = 0; u < Cow->Units && NT_SUCCESS(status); u++)
    {
        int8 *image = Cow->Buffer[u];
        if (!image && !CowStale(Cow, u))
            continue;
        if (!image)
        {
            status = CowLoadUnit(IrpContext, Vcb, Cow, u, scratch);
            image = scratch;
        }
        if (NT_SUCCESS(status))
            status = CowStoreUnit(IrpContext, Vcb, Cow, u, target, image);
    }
    MyFreePool__(scratch);
    if (NT_SUCCESS(status))
        status = CowCommit(IrpContext, Vcb, Cow, target);
    if (Cow->Region != target)
        return status; // nothing committed; the changes stay buffered
    /* The old region now lags exactly by the units written from memory. */
    RtlZeroMemory(Cow->Stale, (Cow->Units + 7) / 8);
    for (u = 0; u < Cow->Units; u++)
    {
        if (Cow->Buffer[u])
        {
            Cow->Stale[u >> 3] |= (uint8)(1 << (u & 7));
            MyFreePool__(Cow->Buffer[u]);
            Cow->Buffer[u] = NULL;
        }
    }
    Cow->DirtyUnits = 0;
    Cow->Checkpoints++;
    InterlockedIncrement(&Vcb->CowCheckpointSerial);
    return status;
}

/*
 * A read or write that doesn't wait for the disk holds only the main resource
 * once it is on its way. A write can replace the blocks it uses meanwhile, and
 * they must not be used again until it is done. So this counts it, with the
 * paging resource still held, until the completion routine takes it off the
 * count returned. A checkpoint that frees replaced blocks has new ones counted
 * apart (CowTurnReads) and waits until the ones before are done.
 */
volatile LONG *
UDFCowCountRead(IN PVCB Vcb)
{
    volatile LONG *count;
    KIRQL irql;

    KeAcquireSpinLock(&Vcb->CowReadsLock, &irql);
    count = &Vcb->CowReads[Vcb->CowReadsTurn];
    InterlockedIncrement(count);
    KeReleaseSpinLock(&Vcb->CowReadsLock, irql);
    return count;
}

/* One at a time, each followed by CowWaitForReads, so the count new ones go
 * to is at 0 when they start. */
static volatile LONG *
CowTurnReads(PVCB Vcb)
{
    volatile LONG *before;
    KIRQL irql;

    KeAcquireSpinLock(&Vcb->CowReadsLock, &irql);
    before = &Vcb->CowReads[Vcb->CowReadsTurn];
    Vcb->CowReadsTurn ^= 1;
    KeReleaseSpinLock(&Vcb->CowReadsLock, irql);
    return before;
}

static VOID
CowWaitForReads(volatile LONG *Before)
{
    LARGE_INTEGER delay;

    delay.QuadPart = -10LL * 1000;
    while (InterlockedCompareExchange(Before, 0, 0))
        KeDelayExecutionThread(KernelMode, FALSE, &delay);
}

/* ReplacedOnly leaves all frees waiting but those of blocks that writes
 * replaced, so it can follow another checkpoint at once. */
static NTSTATUS
CowCheckpoint(PIRP_CONTEXT IrpContext, PVCB Vcb, BOOLEAN ReplacedOnly)
{
    PUDF_COW cow = Vcb->Cow;
    PUDF_COW_FREE ready = NULL, replaced;
    volatile LONG *reads = NULL;
    NTSTATUS status;

    if (!cow)
        return STATUS_SUCCESS;
    /* A free waits until the checkpoint after the one that follows it, so
     * the sector write that dropped the reference is committed first. For
     * replaced blocks that write came first: this checkpoint commits it. */
    UDFAcquireResourceExclusive(&(Vcb->BitMapResource1), TRUE);
    replaced = cow->Replaced;
    cow->Replaced = NULL;
    if (!ReplacedOnly)
    {
        ready = cow->Waiting;
        cow->Waiting = cow->Pending;
        cow->Pending = NULL;
    }
    cow->Freeing++;
    UDFReleaseResource(&(Vcb->BitMapResource1));

    KeEnterCriticalRegion();
    ExAcquireResourceExclusiveLite(&Vcb->CowEntryResource, TRUE);
    CowLock(Vcb, TRUE);
    if (replaced)
        reads = CowTurnReads(Vcb);
    status = CowCheckpointLocked(IrpContext, Vcb, cow);
    CowUnlock(Vcb);
    if (reads)
        CowWaitForReads(reads);
    ExReleaseResourceLite(&Vcb->CowEntryResource);
    KeLeaveCriticalRegion();

    if (NT_SUCCESS(status))
    {
        CowApplyFrees(Vcb, cow, replaced);
        CowApplyFrees(Vcb, cow, ready);
    }
    UDFAcquireResourceExclusive(&(Vcb->BitMapResource1), TRUE);
    if (!NT_SUCCESS(status))
    {
        cow->Replaced = CowJoin(replaced, cow->Replaced);
        cow->Waiting = CowJoin(ready, cow->Waiting);
    }
    cow->Freeing--;
    UDFReleaseResource(&(Vcb->BitMapResource1));
    return status;
}

/*
 * A file entry whose allocation descriptors don't all fit in its block takes
 * several metadata writes. The background checkpoint can run between them,
 * since it stops waiting for the volume resource after a while, and would
 * then commit a list that is part old and part new. So checkpoints are kept
 * out from the first of those writes to the last. No metadata blocks may be
 * allocated in between: that can start a checkpoint. TRUE if UDFCowEndEntry
 * has something to end.
 */
BOOLEAN
UDFCowBeginEntry(IN PVCB Vcb)
{
    if (!Vcb->Cow)
        return FALSE;
    KeEnterCriticalRegion();
    /* Doesn't queue behind a waiting checkpoint. A shrink writes the entry
     * with BitMapResource1 held, which an entry write that the checkpoint
     * is waiting for can need. */
    ExAcquireSharedStarveExclusive(&Vcb->CowEntryResource, TRUE);
    return TRUE;
}

VOID
UDFCowEndEntry(IN PVCB Vcb, IN OUT PBOOLEAN Held)
{
    if (!*Held)
        return;
    *Held = FALSE;
    ExReleaseResourceLite(&Vcb->CowEntryResource);
    KeLeaveCriticalRegion();
}

/*
 * Take the volume resource exclusive so no create, delete, rename or
 * cleanup is half done when the checkpoint records the metadata. Every
 * such operation holds that resource while it writes. Never blocks: a
 * blocked waiter would deadlock with UDFCowStop called by an owner, so it
 * polls, and after about three seconds of constant activity it gives up
 * and checkpoints anyway (the old behaviour) rather than never committing.
 * Shared is enough to keep all of them out but creates.
 */
static BOOLEAN
CowQuiesce(PVCB Vcb, PUDF_COW Cow, BOOLEAN Exclusive)
{
    LARGE_INTEGER delay;
    ULONG i;

    delay.QuadPart = -10LL * 1000 * 20;
    for (i = 0; i < UDF_COW_QUIESCE_TRIES; i++)
    {
        if (Exclusive ? ExAcquireResourceExclusiveLite(&Vcb->VcbResource, FALSE)
                      : ExAcquireSharedStarveExclusive(&Vcb->VcbResource, FALSE))
            return TRUE;
        if (Cow && Cow->Stop)
            return FALSE;
        KeDelayExecutionThread(KernelMode, FALSE, &delay);
    }
    return FALSE;
}

static VOID NTAPI
CowThread(PVOID Context)
{
    PVCB Vcb = (PVCB)Context;
    PUDF_COW cow = Vcb->Cow;
    LARGE_INTEGER timeout;
    struct IRP_CONTEXT irpContext;
    BOOLEAN held;

    timeout.QuadPart = -10LL * 1000 * 1000 * UDF_COW_INTERVAL_SEC;
    for (;;)
    {
        KeWaitForSingleObject(&cow->Wake, Executive, KernelMode, FALSE, &timeout);
        if (cow->Stop)
            break;
        if (Vcb->VcbCondition != VcbMounted || FlagOn(Vcb->VcbState, VCB_STATE_VOLUME_READ_ONLY | UDF_VCB_FLAGS_DEAD) ||
            (!cow->DirtyUnits && !cow->Pending && !cow->Waiting && !cow->Replaced))
            continue;
        RtlZeroMemory(&irpContext, sizeof(irpContext));
        irpContext.NodeIdentifier.NodeTypeCode = UDF_NODE_TYPE_IRP_CONTEXT;
        irpContext.NodeIdentifier.NodeByteSize = sizeof(irpContext);
        irpContext.MajorFunction = IRP_MJ_FLUSH_BUFFERS;
        irpContext.Vcb = Vcb;
        irpContext.RealDevice = Vcb->Vpb->RealDevice;
        irpContext.Flags = IRP_CONTEXT_FLAG_ON_STACK | IRP_CONTEXT_FLAG_WAIT;
        KeEnterCriticalRegion();
        held = CowQuiesce(Vcb, cow, TRUE);
        if (!cow->Stop)
            (VOID) CowCheckpoint(&irpContext, Vcb, FALSE);
        if (held)
            ExReleaseResourceLite(&Vcb->VcbResource);
        KeLeaveCriticalRegion();
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

/*
 * Make everything written so far durable, for a flush request. Call it
 * without holding the volume resource when possible, so the checkpoint
 * waits for other operations to finish their writes.
 */
NTSTATUS
UDFCowSync(IN PIRP_CONTEXT IrpContext, IN PVCB Vcb)
{
    NTSTATUS status;
    BOOLEAN held = FALSE;

    if (!Vcb->Cow)
        return STATUS_SUCCESS;
    KeEnterCriticalRegion();
    if (!ExIsResourceAcquiredSharedLite(&Vcb->VcbResource))
    {
        ExAcquireResourceExclusiveLite(&Vcb->VcbResource, TRUE);
        held = TRUE;
    }
    UDFAcquireResourceShared(&(Vcb->MetadataGrowResource), TRUE);
    status = CowCheckpoint(IrpContext, Vcb, FALSE);
    UDFReleaseResource(&(Vcb->MetadataGrowResource));
    if (held)
        ExReleaseResourceLite(&Vcb->VcbResource);
    KeLeaveCriticalRegion();
    return status;
}

static VOID
CowStopThread(PUDF_COW Cow)
{
    if (!Cow->Thread)
        return;
    InterlockedExchange(&Cow->Stop, 1);
    KeSetEvent(&Cow->Wake, IO_NO_INCREMENT, FALSE);
    KeWaitForSingleObject(Cow->Thread, Executive, KernelMode, FALSE, NULL);
    ObDereferenceObject(Cow->Thread);
    Cow->Thread = NULL;
}

static VOID
CowFree(PUDF_COW Cow)
{
    uint32 u;

    if (Cow->Buffer)
    {
        for (u = 0; u < Cow->Units; u++)
            if (Cow->Buffer[u])
                MyFreePool__(Cow->Buffer[u]);
        MyFreePool__(Cow->Buffer);
    }
    if (Cow->Stale)
        MyFreePool__(Cow->Stale);
    for (u = 0; u < Cow->AltMapCount; u++)
        MyFreePool__(Cow->AltMaps[u]);
    CowFreeList(Cow->Pending);
    CowFreeList(Cow->Waiting);
    CowFreeList(Cow->Replaced);
    MyFreePool__(Cow);
}

/* Build the extent list of a Metadata (Mirror) File; FALSE if this layout
 * cannot be committed with one FE sector. */
static BOOLEAN
CowBuildRuns(PVCB Vcb, PUDF_FILE_INFO FileInfo, PUDF_COW_RUN Runs, uint32 *Count)
{
    PEXTENT_MAP map = FileInfo->Dloc->DataLoc.Mapping;
    uint16 allocMode = ((PFILE_ENTRY)FileInfo->Dloc->FileEntry)->icbTag.flags & ICB_FLAG_ALLOC_MASK;
    uint32 adSize, i, lbn = 0;

    if (!map || !FileInfo->Dloc->FELoc.Mapping ||
        (allocMode != ICB_FLAG_AD_SHORT && allocMode != ICB_FLAG_AD_LONG))
        return FALSE;
    adSize = allocMode == ICB_FLAG_AD_SHORT ? sizeof(SHORT_AD) : sizeof(LONG_AD);
    for (i = 0; map[i].extLength & UDF_EXTENT_LENGTH_MASK; i++)
    {
        uint32 bytes = map[i].extLength & UDF_EXTENT_LENGTH_MASK;
        if (i == UDF_COW_MAX_RUNS || (map[i].extLength >> 30) != EXTENT_RECORDED_ALLOCATED ||
            (bytes & (Vcb->SectorSize - 1)) || !map[i].extLocation)
            return FALSE;
        Runs[i].Lbn = lbn;
        Runs[i].Blocks = bytes >> Vcb->SectorShift;
        Runs[i].Lba[0] = map[i].extLocation;
        Runs[i].Lba[1] = 0;
        lbn += Runs[i].Blocks;
    }
    *Count = i;
    return i && FileInfo->Dloc->FileEntryLen + i * adSize <= Vcb->SectorSize;
}

/* Mark Blocks at Lba allocated in the on-disk space bitmap now, so the
 * second region is never seen as free once a commit refers to it. */
static NTSTATUS
CowMarkOnDisk(PIRP_CONTEXT IrpContext, PVCB Vcb, uint32 Lba, uint32 Blocks, int8 *Sector)
{
    uint32 ref = Vcb->MetadataPhysRef;
    uint32 root = Vcb->Partitions[ref].PartitionRoot;
    uint32 bitmapLba = root + Vcb->Partitions[ref].UspaceBitmap;
    uint32 bit = Lba - root, last = ~0u;
    NTSTATUS status = STATUS_SUCCESS;

    for (; Blocks; Blocks--, bit++)
    {
        uint32 byte = 24 + (bit >> 3);
        uint32 sector = bitmapLba + byte / Vcb->SectorSize;
        if (sector != last)
        {
            if (last != ~0u)
            {
                status = CowRaw(IrpContext, Vcb, last, 1, Sector, TRUE);
                if (!NT_SUCCESS(status))
                    return status;
            }
            status = CowRaw(IrpContext, Vcb, sector, 1, Sector, FALSE);
            if (!NT_SUCCESS(status))
                return status;
            last = sector;
        }
        Sector[byte % Vcb->SectorSize] &= (uint8) ~(1 << (bit & 7));
    }
    if (last != ~0u)
        status = CowRaw(IrpContext, Vcb, last, 1, Sector, TRUE);
    return status;
}

/*
 * Before the first commit that points into the second region: open the
 * integrity record (so a crash makes the next mount check the volume and
 * give the unused region back) and mark the second region in use in the
 * on-disk space bitmap.
 */
static NTSTATUS
CowPrepareAlt(PIRP_CONTEXT IrpContext, PVCB Vcb, PUDF_COW Cow)
{
    NTSTATUS status;
    int8 *sector;
    uint32 i;

    status = UDFOpenIntegrityForWrite(IrpContext, Vcb, FALSE);
    if (!NT_SUCCESS(status))
        return status;
    if (Cow->BitmapUsable)
    {
        sector = (int8 *)MyAllocatePool__(NonPagedPool, Vcb->SectorSize);
        if (!sector)
            return STATUS_INSUFFICIENT_RESOURCES;
        for (i = 0;
             i < Cow->MainRuns + (Cow->Duplicated ? Cow->MirrorRuns : 0) && NT_SUCCESS(status);
             i++)
        {
            PUDF_COW_RUN run = i < Cow->MainRuns ? &Cow->Main[i] : &Cow->Mirror[i - Cow->MainRuns];
            if (run->Lbn < Cow->Limit && run->Lba[1] != run->Lba[0])
                status = CowMarkOnDisk(IrpContext, Vcb, run->Lba[1], run->Blocks, sector);
        }
        MyFreePool__(sector);
        if (!NT_SUCCESS(status))
            return status;
    }
    status = UDFBarrierFlushDevice(Vcb->TargetDeviceObject);
    if (NT_SUCCESS(status))
        Cow->AltOnDisk = TRUE;
    return status;
}

/* Blocks the second region takes from the free space (reported as free,
 * since the region only holds a copy of the metadata). */
uint32
UDFCowReservedBlocks(IN PVCB Vcb)
{
    PUDF_COW cow = Vcb->Cow;
    return cow ? cow->AltBlocks : 0;
}

/* Split the run containing Limit so every run lies wholly below or above
 * it; runs above it keep a single (home) location. */
static BOOLEAN
CowSplitRuns(PUDF_COW_RUN Runs, uint32 *Count, uint32 Limit)
{
    uint32 i;

    for (i = 0; i < *Count; i++)
    {
        PUDF_COW_RUN r = &Runs[i];
        if (Limit > r->Lbn && Limit - r->Lbn < r->Blocks)
        {
            uint32 head = Limit - r->Lbn;
            if (*Count == UDF_COW_MAX_RUNS)
                return FALSE;
            RtlMoveMemory(&Runs[i + 2], &Runs[i + 1], (*Count - i - 1) * sizeof(UDF_COW_RUN));
            Runs[i + 1].Lbn = Limit;
            Runs[i + 1].Blocks = r->Blocks - head;
            Runs[i + 1].Lba[0] = r->Lba[0] + head;
            r->Blocks = head;
            (*Count)++;
            break;
        }
    }
    for (i = 0; i < *Count; i++)
        if (Runs[i].Lbn >= Limit)
            Runs[i].Lba[1] = Runs[i].Lba[0];
    return TRUE;
}

/* First metadata block past the last one in use. */
static uint32
CowUsedEnd(PVCB Vcb, uint32 Blocks)
{
    uint32 b = Blocks;

    while (b)
    {
        if (!(b & 7) && b >= 8 && Vcb->MetadataBitmap[(b >> 3) - 1] == 0xFF)
        {
            b -= 8;
            continue;
        }
        if (!(Vcb->MetadataBitmap[(b - 1) >> 3] & (1 << ((b - 1) & 7))))
            break;
        b--;
    }
    return b;
}

static uint32
CowPickLimit(PVCB Vcb, PUDF_COW Cow, uint32 MinLimit)
{
    uint32 used, limit, headroom;

    used = CowUsedEnd(Vcb, Cow->MetadataBlocks);
    limit = max(used, MinLimit);
    headroom = max((uint32)UDF_COW_HEADROOM, limit / 4);
    if (limit > Cow->MetadataBlocks - min(headroom, Cow->MetadataBlocks))
        return Cow->MetadataBlocks;
    limit += headroom;
    limit = (limit + Cow->UnitBlocks - 1) / Cow->UnitBlocks * Cow->UnitBlocks;
    return min(limit, Cow->MetadataBlocks);
}

static NTSTATUS
CowStartEx(IN PIRP_CONTEXT IrpContext, IN PVCB Vcb, IN uint32 MinLimit)
{
    PUDF_COW cow;
    NTSTATUS status = STATUS_NOT_SUPPORTED;
    uint32 i, u, ref, align, adSize;
    int8 *sector = NULL;
    HANDLE thread;
    BOOLEAN bitmapUsable;

    ref = Vcb->MetadataPhysRef;
    if (Vcb->Cow || Vcb->VcbCondition != VcbMounted ||
        FlagOn(Vcb->VcbState, VCB_STATE_VOLUME_READ_ONLY | UDF_VCB_FLAGS_DEAD) ||
        !Vcb->MetadataFileInfo || !Vcb->MetadataMirrorFileInfo || !Vcb->MetadataBitmap ||
        Vcb->SectorSize != 512 || Vcb->CDR_Mode || Vcb->SparingTable || ref >= Vcb->PartitionMaps ||
        !Vcb->MetadataBitCount)
        return STATUS_NOT_SUPPORTED;
    bitmapUsable = Vcb->Partitions[ref].UspaceBitmap != 0xFFFFFFFF &&
                   Vcb->Partitions[ref].UspaceBitmap < Vcb->Partitions[ref].PartitionLen;

    cow = (PUDF_COW)MyAllocatePool__(NonPagedPool, sizeof(UDF_COW));
    if (!cow)
        return STATUS_INSUFFICIENT_RESOURCES;
    RtlZeroMemory(cow, sizeof(UDF_COW));
    cow->Duplicated = (Vcb->MetadataFlags & UDF_METADATA_DUPLICATED) != 0;
    if (!CowBuildRuns(Vcb, Vcb->MetadataFileInfo, cow->Main, &cow->MainRuns) ||
        (cow->Duplicated
             ? !CowBuildRuns(Vcb, Vcb->MetadataMirrorFileInfo, cow->Mirror, &cow->MirrorRuns)
             : Vcb->MetadataMirrorFileInfo->Dloc->FileEntryLen + cow->MainRuns * sizeof(LONG_AD) >
                   Vcb->SectorSize))
        goto fail;
    cow->MetadataBlocks = Vcb->MetadataBitCount;
    if (cow->Main[cow->MainRuns - 1].Lbn + cow->Main[cow->MainRuns - 1].Blocks <
        cow->MetadataBlocks)
        goto fail;
    cow->UnitBlocks = UDF_COW_UNIT_BLOCKS;
    cow->UnitBytes = UDF_COW_UNIT_BLOCKS << Vcb->SectorShift;

    /* Cover the blocks in use plus headroom, not the whole area. */
    UDFAcquireResourceExclusive(&(Vcb->BitMapResource1), TRUE);
    cow->Limit = CowPickLimit(Vcb, cow, MinLimit);
    UDFReleaseResource(&(Vcb->BitMapResource1));
    if (!CowSplitRuns(cow->Main, &cow->MainRuns, cow->Limit) ||
        (cow->Duplicated && !CowSplitRuns(cow->Mirror, &cow->MirrorRuns, cow->Limit)))
        goto fail;
    adSize = (((PFILE_ENTRY)Vcb->MetadataFileInfo->Dloc->FileEntry)->icbTag.flags &
              ICB_FLAG_ALLOC_MASK) == ICB_FLAG_AD_SHORT
                 ? sizeof(SHORT_AD)
                 : sizeof(LONG_AD);
    if (Vcb->MetadataFileInfo->Dloc->FileEntryLen + cow->MainRuns * adSize > Vcb->SectorSize ||
        Vcb->MetadataMirrorFileInfo->Dloc->FileEntryLen +
                (cow->Duplicated ? cow->MirrorRuns : cow->MainRuns) * sizeof(LONG_AD) >
            Vcb->SectorSize)
        goto fail;
    cow->Units = (cow->MetadataBlocks + cow->UnitBlocks - 1) / cow->UnitBlocks;
    cow->Buffer = (int8 **)MyAllocatePool__(NonPagedPool, cow->Units * sizeof(int8 *));
    cow->Stale = (uint8 *)MyAllocatePool__(NonPagedPool, (cow->Units + 7) / 8);
    sector = (int8 *)MyAllocatePool__(NonPagedPool, Vcb->SectorSize);
    if (!cow->Buffer || !cow->Stale || !sector)
    {
        status = STATUS_INSUFFICIENT_RESOURCES;
        goto fail;
    }
    RtlZeroMemory(cow->Buffer, cow->Units * sizeof(int8 *));
    RtlZeroMemory(cow->Stale, (cow->Units + 7) / 8);

    /* The second region is marked in use on disk only when the first
     * checkpoint is about to use it (CowPrepareAlt), so mounting and
     * closing a volume without changes leaves its bitmap untouched. */
    cow->BitmapUsable = bitmapUsable;

    /* Second region: one aligned run per extent, the same size. */
    align = Vcb->MetadataAlignUnit ? Vcb->MetadataAlignUnit : 1;
    for (i = 0; i < cow->MainRuns + (cow->Duplicated ? cow->MirrorRuns : 0); i++)
    {
        PUDF_COW_RUN run = i < cow->MainRuns ? &cow->Main[i] : &cow->Mirror[i - cow->MainRuns];
        if (run->Lbn >= cow->Limit)
            continue;
        status = UDFAllocAlignedRun(IrpContext,
                                    Vcb,
                                    run->Blocks,
                                    align,
                                    &run->Lba[1],
                                    &cow->AltMaps[cow->AltMapCount]);
        if (!NT_SUCCESS(status))
            goto fail;
        cow->AltMapCount++;
        cow->AltBlocks += run->Blocks;
    }

    /* The second region holds nothing yet: the first checkpoint copies
     * every unit up to the last block in use. Free blocks below it are
     * copied too, since a damaged bitmap can show a block in use as free. */
    UDFAcquireResourceExclusive(&(Vcb->BitMapResource1), TRUE);
    {
        uint32 usedUnits =
            (CowUsedEnd(Vcb, cow->MetadataBlocks) + cow->UnitBlocks - 1) / cow->UnitBlocks;
        for (u = 0; u < usedUnits && u < cow->Units; u++)
            cow->Stale[u >> 3] |= (uint8)(1 << (u & 7));
    }
    UDFReleaseResource(&(Vcb->BitMapResource1));

    KeInitializeEvent(&cow->Wake, SynchronizationEvent, FALSE);
    UDFAcquireResourceExclusive(&(Vcb->BitMapResource1), TRUE);
    /* Something may have been allocated past Limit before COW was on. */
    if (CowUsedEnd(Vcb, cow->MetadataBlocks) > cow->Limit)
    {
        UDFReleaseResource(&(Vcb->BitMapResource1));
        status = STATUS_RETRY;
        goto fail;
    }
    CowLock(Vcb, TRUE);
    InterlockedIncrement(&Vcb->CowCheckpointSerial);
    Vcb->Cow = cow;
    CowUnlock(Vcb);
    UDFReleaseResource(&(Vcb->BitMapResource1));

    status = PsCreateSystemThread(&thread, THREAD_ALL_ACCESS, NULL, NULL, NULL, CowThread, Vcb);
    if (NT_SUCCESS(status))
    {
        status = ObReferenceObjectByHandle(thread,
                                           THREAD_ALL_ACCESS,
                                           NULL,
                                           KernelMode,
                                           &cow->Thread,
                                           NULL);
        ZwClose(thread);
    }
    if (!NT_SUCCESS(status))
    {
        /* Without the thread, checkpoints still run on every flush. */
        cow->Thread = NULL;
        status = STATUS_SUCCESS;
    }
    MyFreePool__(sector);
    UDFPrint(("UDF COW: on, %lu of %lu metadata blocks in %lu+%lu extents\n",
              (ULONG)cow->Limit,
              (ULONG)cow->MetadataBlocks,
              (ULONG)cow->MainRuns,
              (ULONG)cow->MirrorRuns));
    return STATUS_SUCCESS;

fail:
    for (i = 0; i < cow->AltMapCount; i++)
        UDFMarkSpaceAsXXX(Vcb, 0, cow->AltMaps[i], AS_DISCARDED);
    if (sector)
        MyFreePool__(sector);
    UDFPrint(("UDF COW: not used for this volume (%lx)\n", status));
    CowFree(cow);
    return status;
}

NTSTATUS
UDFCowStart(IN PIRP_CONTEXT IrpContext, IN PVCB Vcb)
{
    NTSTATUS status;
    int tries;

    for (tries = 0; tries < 3; tries++)
    {
        status = CowStartEx(IrpContext, Vcb, 0);
        if (status != STATUS_RETRY)
            break;
    }
    return status;
}

/* Metadata allocations must stay below this while copy-on-write is on.
 * Called with BitMapResource1 held. */
uint32
UDFCowMetadataLimit(IN PVCB Vcb)
{
    PUDF_COW cow = Vcb->Cow;
    return cow ? cow->Limit : Vcb->MetadataBitCount;
}

/*
 * Cover more of the metadata area without stopping: give the next part a
 * second region too. That part holds only free blocks (allocations stay
 * below Limit), so nothing has to be copied; the next commit records the
 * new extents. FALSE when the layout has no room for more extents.
 */
static BOOLEAN
CowWidenInPlace(PIRP_CONTEXT IrpContext, PVCB Vcb, PUDF_COW Cow, uint32 Want)
{
    UDF_COW_RUN main[UDF_COW_MAX_RUNS], mirror[UDF_COW_MAX_RUNS];
    PEXTENT_MAP maps[2 * UDF_COW_MAX_RUNS];
    uint32 mainRuns, mirrorRuns, limit, i, mapCount = 0, adSize, added = 0;
    int8 *sector;
    BOOLEAN ok = FALSE;
    NTSTATUS status;

    UDFAcquireResourceExclusive(&(Vcb->BitMapResource1), TRUE);
    limit = CowPickLimit(Vcb, Cow, Want);
    UDFReleaseResource(&(Vcb->BitMapResource1));
    if (limit <= Cow->Limit)
        return FALSE;

    CowLock(Vcb, FALSE);
    RtlCopyMemory(main, Cow->Main, sizeof(main));
    RtlCopyMemory(mirror, Cow->Mirror, sizeof(mirror));
    mainRuns = Cow->MainRuns;
    mirrorRuns = Cow->MirrorRuns;
    CowUnlock(Vcb);

    if (!CowSplitRuns(main, &mainRuns, limit) ||
        (Cow->Duplicated && !CowSplitRuns(mirror, &mirrorRuns, limit)) ||
        Cow->AltMapCount + mainRuns + mirrorRuns > 2 * UDF_COW_MAX_RUNS)
        return FALSE;
    adSize = (((PFILE_ENTRY)Vcb->MetadataFileInfo->Dloc->FileEntry)->icbTag.flags &
              ICB_FLAG_ALLOC_MASK) == ICB_FLAG_AD_SHORT
                 ? sizeof(SHORT_AD)
                 : sizeof(LONG_AD);
    if (Vcb->MetadataFileInfo->Dloc->FileEntryLen + mainRuns * adSize > Vcb->SectorSize ||
        Vcb->MetadataMirrorFileInfo->Dloc->FileEntryLen +
                (Cow->Duplicated ? mirrorRuns : mainRuns) * sizeof(LONG_AD) >
            Vcb->SectorSize)
        return FALSE;
    sector = (int8 *)MyAllocatePool__(NonPagedPool, Vcb->SectorSize);
    if (!sector)
        return FALSE;

    for (i = 0; i < mainRuns + (Cow->Duplicated ? mirrorRuns : 0); i++)
    {
        PUDF_COW_RUN run = i < mainRuns ? &main[i] : &mirror[i - mainRuns];
        uint32 align = Vcb->MetadataAlignUnit ? Vcb->MetadataAlignUnit : 1;
        if (run->Lbn < Cow->Limit || run->Lbn >= limit)
            continue;
        status =
            UDFAllocAlignedRun(IrpContext, Vcb, run->Blocks, align, &run->Lba[1], &maps[mapCount]);
        if (!NT_SUCCESS(status))
            goto done;
        mapCount++;
        added += run->Blocks;
        if (Cow->AltOnDisk && Cow->BitmapUsable &&
            !NT_SUCCESS(CowMarkOnDisk(IrpContext, Vcb, run->Lba[1], run->Blocks, sector)))
            goto done;
    }

    UDFAcquireResourceExclusive(&(Vcb->BitMapResource1), TRUE);
    CowLock(Vcb, TRUE);
    RtlCopyMemory(Cow->Main, main, sizeof(main));
    RtlCopyMemory(Cow->Mirror, mirror, sizeof(mirror));
    Cow->MainRuns = mainRuns;
    Cow->MirrorRuns = mirrorRuns;
    for (i = 0; i < mapCount; i++)
        Cow->AltMaps[Cow->AltMapCount++] = maps[i];
    Cow->AltBlocks += added;
    mapCount = 0;
    Cow->Limit = limit;
    CowUnlock(Vcb);
    UDFReleaseResource(&(Vcb->BitMapResource1));
    UDFPrint(("UDF COW: now covering %lu metadata blocks\n", (ULONG)limit));
    ok = TRUE;
done:
    for (i = 0; i < mapCount; i++)
    {
        UDFMarkSpaceAsXXX(Vcb, 0, maps[i], AS_DISCARDED);
        MyFreePool__(maps[i]);
    }
    MyFreePool__(sector);
    return ok;
}

/* Cover at least Blocks more metadata blocks: in place when possible,
 * otherwise by rebuilding the second region. */
NTSTATUS
UDFCowWiden(IN PIRP_CONTEXT IrpContext, IN PVCB Vcb, IN uint32 Blocks)
{
    PUDF_COW cow = Vcb->Cow;
    uint32 want;
    NTSTATUS status;
    int tries;

    if (!cow)
        return STATUS_SUCCESS;
    want = cow->Limit + Blocks;
    if (CowWidenInPlace(IrpContext, Vcb, cow, want))
        return STATUS_SUCCESS;
    status = UDFCowStop(IrpContext, Vcb);
    if (!NT_SUCCESS(status))
        return status;
    for (tries = 0; tries < 3; tries++)
    {
        status = CowStartEx(IrpContext, Vcb, want);
        if (status != STATUS_RETRY)
            break;
    }
    /* Without copy-on-write the allocation proceeds over the whole area. */
    return STATUS_SUCCESS;
}

static NTSTATUS
CowStopHeld(PIRP_CONTEXT IrpContext, PVCB Vcb)
{
    PUDF_COW cow = Vcb->Cow;
    PUDF_COW_FREE all;
    NTSTATUS status;
    int8 *scratch;
    uint32 u, i;

    if (!cow)
        return STATUS_SUCCESS;
    CowStopThread(cow);

    status = CowCheckpoint(IrpContext, Vcb, FALSE);
    if (!NT_SUCCESS(status))
        return status;

    /* Other threads can have written metadata since. That is only in memory,
     * so commit it too, and turn copy-on-write off before there is more. */
    KeEnterCriticalRegion();
    ExAcquireResourceExclusiveLite(&Vcb->CowEntryResource, TRUE);
    CowLock(Vcb, TRUE);
    status = CowCheckpointLocked(IrpContext, Vcb, cow);
    if (NT_SUCCESS(status) && cow->Region != 0)
    {
        scratch = (int8 *)MyAllocatePool__(NonPagedPool, cow->UnitBytes);
        status = scratch ? STATUS_SUCCESS : STATUS_INSUFFICIENT_RESOURCES;
        for (u = 0; u < cow->Units && NT_SUCCESS(status); u++)
        {
            if (!CowStale(cow, u))
                continue;
            status = CowLoadUnit(IrpContext, Vcb, cow, u, scratch);
            if (NT_SUCCESS(status))
                status = CowStoreUnit(IrpContext, Vcb, cow, u, 0, scratch);
        }
        if (scratch)
            MyFreePool__(scratch);
        if (NT_SUCCESS(status))
            status = CowCommit(IrpContext, Vcb, cow, 0);
    }
    if (!cow->DirtyUnits && cow->Region == 0)
        Vcb->Cow = NULL;
    CowUnlock(Vcb);
    ExReleaseResourceLite(&Vcb->CowEntryResource);
    KeLeaveCriticalRegion();
    if (Vcb->Cow)
        return NT_SUCCESS(status) ? STATUS_UNSUCCESSFUL : status;

    /* Frees that found it on had this lock; they are all in the lists now. */
    UDFAcquireResourceExclusive(&(Vcb->BitMapResource1), TRUE);
    all = CowJoin(cow->Replaced, CowJoin(cow->Waiting, cow->Pending));
    cow->Replaced = cow->Waiting = cow->Pending = NULL;
    UDFReleaseResource(&(Vcb->BitMapResource1));

    CowWaitForReads(CowTurnReads(Vcb));
    CowApplyFrees(Vcb, NULL, all);
    for (i = 0; i < cow->AltMapCount; i++)
        UDFMarkSpaceAsXXX(Vcb, 0, cow->AltMaps[i], AS_DISCARDED);
    UDFPrint(("UDF COW: off after %lu checkpoints, %lu file data blocks moved\n",
              (ULONG)cow->Checkpoints,
              (ULONG)cow->DataBlocksMoved));
    CowFree(cow);
    return status;
}

/*
 * Commit what is buffered, move the disk back to the home region, free the
 * second region and turn copy-on-write off. Used before a full volume
 * flush and before the Metadata File grows, since both rewrite its FEs.
 */
NTSTATUS
UDFCowStop(IN PIRP_CONTEXT IrpContext, IN PVCB Vcb)
{
    NTSTATUS status;

    if (ExIsResourceAcquiredExclusiveLite(&Vcb->BitMapResource1))
        return Vcb->Cow ? STATUS_CANT_WAIT : STATUS_SUCCESS;
    UDFAcquireResourceExclusive(&(Vcb->MetadataGrowResource), TRUE);
    status = CowStopHeld(IrpContext, Vcb);
    UDFReleaseResource(&(Vcb->MetadataGrowResource));
    return status;
}

/* Volume teardown: no I/O is possible any more. */
VOID
UDFCowTeardown(IN PVCB Vcb)
{
    PUDF_COW cow = Vcb->Cow;

    if (!cow)
        return;
    CowStopThread(cow);
    Vcb->Cow = NULL;
    CowFree(cow);
}

/*
 * File data copy-on-write.
 */

/* Room a file mapping is known to have, in entries with the terminator.
 * Mappings are allocated through mem.h and never hold more than they were
 * allocated for, so at least this much room follows from the entries they
 * hold (see MyAlignSize__). After joins lower the count, the buffer can have
 * more room than this. */
#define CowMapRoom(Entries) (MyAlignSize__((Entries) * sizeof(EXTENT_MAP)) / sizeof(EXTENT_MAP))

/* Make Last cover E too if E continues it on disk. Data kept inside the
 * metadata area (old layouts) stays in the entries it has: its blocks are
 * numbered through the Metadata File. */
static BOOLEAN
CowJoinExtent(PVCB Vcb, PEXTENT_MAP Last, PEXTENT_MAP E)
{
    EXTENT_MAP joined = *Last;

    if (!UDFJoinExtents(Vcb->SectorShift, &joined, E) ||
        (Vcb->Cow && (CowInRuns(Vcb->Cow, Last->extLocation) || CowInRuns(Vcb->Cow, E->extLocation))))
        return FALSE;
    *Last = joined;
    return TRUE;
}

/* Add E after Out[*Count - 1], joining the two when E continues it on disk. */
static VOID
CowAppend(PVCB Vcb, PEXTENT_MAP Out, uint32 *Count, PEXTENT_MAP E)
{
    if (!*Count || !CowJoinExtent(Vcb, &Out[*Count - 1], E))
        Out[(*Count)++] = *E;
}

/* Write into Out the entries that replace Map[Lo, Hi) (Lo starting at block
 * LoPos) so the recorded blocks of [First, End) come from New, in order.
 * Freed receives the old blocks that were replaced. Out must have room for
 * 3 * (Hi - Lo) + (entries in New); Freed for the recorded extents in the
 * range. Pure, so it can be tested on the host. */
static VOID
CowRelocateRange(
    PVCB Vcb,
    PEXTENT_MAP Map,
    uint32 Lo,
    uint32 Hi,
    uint32 LoPos,
    uint32 First,
    uint32 End,
    PEXTENT_MAP New,
    PEXTENT_MAP Out,
    uint32 *OutCount,
    PEXTENT_MAP Freed,
    uint32 *FreedCount)
{
    uint32 i, nr = 0, nrUsed = 0, pos = LoPos, BSh = Vcb->SectorShift;
    EXTENT_MAP e;

    for (i = Lo; i < Hi; i++)
    {
        uint32 bytes = Map[i].extLength & UDF_EXTENT_LENGTH_MASK;
        uint32 flags = Map[i].extLength & ~UDF_EXTENT_LENGTH_MASK;
        uint32 blocks = (bytes + (1 << BSh) - 1) >> BSh;
        uint32 s = pos, t = pos + blocks, a, b, left;

        pos = t;
        if (t <= First || s >= End || flags != (EXTENT_RECORDED_ALLOCATED << 30))
        {
            CowAppend(Vcb, Out, OutCount, &Map[i]);
            continue;
        }
        a = max(s, First);
        b = min(t, End);
        if (a > s)
        {
            e.extLocation = Map[i].extLocation;
            e.extLength = ((a - s) << BSh) | flags;
            CowAppend(Vcb, Out, OutCount, &e);
        }
        e.extLocation = Map[i].extLocation + (a - s);
        e.extLength = (b - a) << BSh;
        CowAppend(Vcb, Freed, FreedCount, &e);
        /* bytes of this extent inside the range (a short tail stays short) */
        left = min(bytes, (b - s) << BSh) - ((a - s) << BSh);
        while (left)
        {
            uint32 have = ((New[nr].extLength & UDF_EXTENT_LENGTH_MASK) >> BSh) - nrUsed;
            uint32 take = min(have << BSh, left);
            uint32 used = (take + (1 << BSh) - 1) >> BSh;

            e.extLocation = New[nr].extLocation + nrUsed;
            e.extLength = take; // recorded
            CowAppend(Vcb, Out, OutCount, &e);
            nrUsed += used;
            left -= take;
            if (nrUsed == ((New[nr].extLength & UDF_EXTENT_LENGTH_MASK) >> BSh))
            {
                nr++;
                nrUsed = 0;
            }
        }
        if (b < t)
        {
            e.extLocation = Map[i].extLocation + (b - s);
            e.extLength = (bytes - ((b - s) << BSh)) | flags;
            CowAppend(Vcb, Out, OutCount, &e);
        }
    }
}

static BOOLEAN
CowDataEligible(PVCB Vcb, PFCB Fcb)
{
    PUDF_FILE_INFO fi = Fcb->FileInfo;
    PUDF_DATALOC_INFO dloc;

    if (!Vcb->Cow || !fi || !(dloc = fi->Dloc) || !dloc->DataLoc.Mapping || dloc->DataLoc.Offset ||
        !dloc->FileEntry || Fcb == Vcb->VolumeDasdFcb ||
        FlagOn(Fcb->FcbState, UDF_FCB_DIRECTORY | UDF_FCB_EMBEDDED_DATA | UDF_FCB_PAGING_FILE) ||
        /* a new file has no committed old contents to keep */
        FlagOn(dloc->FE_Flags, UDF_FE_FLAG_NEW_UNPUBLISHED) ||
        (((PFILE_ENTRY)dloc->FileEntry)->icbTag.flags & ICB_FLAG_ALLOC_MASK) == ICB_FLAG_AD_IN_ICB)
        return FALSE;
    return TRUE;
}

/* The extents Map[Lo, Hi) that blocks [First, End) of a file touch. */
typedef struct _UDF_COW_RANGE
{
    uint32 First;
    uint32 End;
    uint32 Lo;
    uint32 Hi;
    uint32 LoPos;    // block Map[Lo] starts at
    uint32 Recorded; // recorded blocks in the range
    uint32 Parts;    // recorded extents it touches
} UDF_COW_RANGE, *PUDF_COW_RANGE;

/*
 * Marks: where every so many entries of a file's mapping start, so a write
 * finds the entries for its range without adding up a long mapping from the
 * beginning. They are right while DataLoc.Modified is UDF_MAPPING_MARKED.
 * The paging resource is held to read them, and held exclusive to change
 * them.
 *
 * Ahead of every mark some extents are cut into single blocks. The mapping
 * says the same with these spare entries, and a write that adds entries
 * joins that many of them again: only the entries up to there move, not the
 * rest of the mapping. Whoever needs an extent whole joins the pieces with
 * UDFJoinExtents.
 */
#define UDF_COW_MARK_COUNT 500 // UDF_COW_MARKS fits in a page
#define UDF_COW_MARK_STEP 256  // entries between marks, or more in a long mapping
#define UDF_COW_MARKS_FROM 256 // entries; a shorter mapping has no marks
#define UDF_COW_SPARE_PART 8   // one spare entry for this many others
#define UDF_COW_SPARE_ONCE 64  // spare entries one write makes at most
#define UDF_COW_MISSES 16      // writes without spare entries before they are set anew

typedef struct _UDF_COW_MARK
{
    uint32 Index; // entry of the mapping
    uint32 Block; // block of the file it starts at
} UDF_COW_MARK, *PUDF_COW_MARK;

typedef struct _UDF_COW_MARKS
{
    int64 Bytes;    // the mapping's extents add up to
    uint32 Entries; // in the mapping, without the terminator
    uint32 Limit;   // with more entries than this the marks are set anew
    uint32 Spare;   // about this many of the entries are spare
    uint32 Misses;  // writes that found no spare entries
    uint32 Count;   // marks in use; the first is the start of the file
    UDF_COW_MARK Mark[UDF_COW_MARK_COUNT];
} UDF_COW_MARKS, *PUDF_COW_MARKS;

static uint32
CowEntryBlocks(PEXTENT_MAP Entry, uint32 BSh)
{
    return ((Entry->extLength & UDF_EXTENT_LENGTH_MASK) + (1 << BSh) - 1) >> BSh;
}

/* The last mark at or before Block. */
static PUDF_COW_MARK
CowFindMark(PUDF_COW_MARKS Marks, uint32 Block)
{
    uint32 lo = 0, hi = Marks->Count, mid;

    while (hi - lo > 1)
    {
        mid = (lo + hi) / 2;
        if (Marks->Mark[mid].Block <= Block)
            lo = mid;
        else
            hi = mid;
    }
    return &Marks->Mark[lo];
}

/* How many single blocks can be cut off an extent and joined again. */
static uint32
CowCanCut(PVCB Vcb, PEXTENT_MAP Entry)
{
    if ((Entry->extLength >> 30) != EXTENT_RECORDED_ALLOCATED || !Entry->extLocation ||
        (Vcb->Cow && CowInRuns(Vcb->Cow, Entry->extLocation)))
        return 0;
    return CowEntryBlocks(Entry, Vcb->SectorShift) - 1;
}

/* Cut single blocks off the ends of the extents in List, the last extent
 * first, until they take More entries more. Returns how many there are then:
 * fewer when the extents have no more blocks. List has room for them. */
static uint32
CowCutExtents(PVCB Vcb, PEXTENT_MAP List, uint32 Count, uint32 More)
{
    uint32 i, to, blocks, can = 0, BSh = Vcb->SectorShift;
    EXTENT_MAP e;

    for (i = 0; i < Count; i++)
        can += CowCanCut(Vcb, &List[i]);
    Count += min(More, can);
    for (to = Count; i < to; List[--to] = e)
    {
        e = List[--i];
        for (blocks = CowCanCut(Vcb, &e); blocks && to - 1 > i; blocks--)
        {
            to--;
            List[to].extLocation = e.extLocation + blocks;
            List[to].extLength = e.extLength - (blocks << BSh);
            e.extLength = blocks << BSh;
        }
    }
    return Count;
}

/* Join extents in Map[From, To) that continue each other until there are
 * Count entries fewer, and move the entries before them up so the free ones
 * are at From. FALSE, with nothing changed, if there are not that many. */
static BOOLEAN
CowTakeSpare(PVCB Vcb, PEXTENT_MAP Map, uint32 From, uint32 To, uint32 Count)
{
    uint32 at[8], found = 0, i;
    EXTENT_MAP e = {0};

    if (Count > RTL_NUMBER_OF(at))
        return FALSE;
    for (i = From; i < To && found < Count; i++)
    {
        if (i > From && CowJoinExtent(Vcb, &e, &Map[i]))
            at[found++] = i;
        else
            e = Map[i];
    }
    if (found < Count)
        return FALSE;
    for (i = 0; i < Count; i++)
    {
        Map[at[i] - 1].extLength += Map[at[i]].extLength;
        RtlMoveMemory(&Map[From + i + 1], &Map[From + i], (at[i] - From - i) * sizeof(EXTENT_MAP));
    }
    return TRUE;
}

/*
 * Set the marks evenly over the mapping, with spare entries ahead of each,
 * and join whatever else can be. That takes a new buffer; without memory for
 * it the mapping stays as it is and only gets the marks. FALSE if it is too
 * short for them or there is no memory for them either.
 */
static BOOLEAN
CowSetMarks(PVCB Vcb, PUDF_DATALOC_INFO Dloc)
{
    PEXTENT_MAP map = Dloc->DataLoc.Mapping, newMap;
    PUDF_COW_MARKS marks = Dloc->CowMarks;
    uint32 n, i, step, first, spare, cut, out = 0, block = 0, BSh = Vcb->SectorShift;
    EXTENT_MAP e;

    for (n = 0; map[n].extLength & UDF_EXTENT_LENGTH_MASK; n++)
        ;
    if (n < UDF_COW_MARKS_FROM)
        return FALSE;
    if (!marks)
    {
        marks = (PUDF_COW_MARKS)MyAllocatePool__(NonPagedPool, sizeof(UDF_COW_MARKS));
        if (!marks)
            return FALSE;
        Dloc->CowMarks = marks;
    }
    step = max(n / (UDF_COW_MARK_COUNT - 1) + 1, UDF_COW_MARK_STEP);
    newMap = (PEXTENT_MAP)MyAllocatePool__(
        NonPagedPool, (n + (n / step + 1) * (step / UDF_COW_SPARE_PART) + 1) * sizeof(EXTENT_MAP));
    RtlZeroMemory(marks, FIELD_OFFSET(UDF_COW_MARKS, Mark));
    for (i = 0; i < n;)
    {
        marks->Mark[marks->Count].Index = first = out;
        marks->Mark[marks->Count++].Block = block;
        spare = newMap ? step / UDF_COW_SPARE_PART : 0;
        while (i < n && (out < first + step || (spare && out < first + 2 * step)))
        {
            e = map[i++];
            while (newMap && i < n && CowJoinExtent(Vcb, &e, &map[i]))
                i++;
            marks->Bytes += e.extLength & UDF_EXTENT_LENGTH_MASK;
            block += CowEntryBlocks(&e, BSh);
            if (newMap)
                newMap[out] = e;
            if (++out < first + step || !spare)
                continue;
            cut = CowCutExtents(Vcb, &newMap[out - 1], 1, spare) - 1;
            out += cut;
            spare -= cut;
            marks->Spare += cut;
        }
    }
    marks->Entries = out;
    marks->Limit = 2 * out;
    if (newMap)
    {
        newMap[out].extLocation = 0;
        newMap[out].extLength = 0;
        Dloc->DataLoc.Mapping = newMap;
        MyFreePool__(map);
    }
    return TRUE;
}

/*
 * The Count entries of Out are about to replace Map[Ws, *We), the first at
 * block WsPos. Make the two numbers the same if possible, so no other entry
 * has to move: with fewer entries, cut Out into spare ones; with more, take
 * spare entries from before the next mark and add their place to the range.
 */
static VOID
CowFitRange(
    PVCB Vcb,
    PUDF_COW_MARKS Marks,
    PEXTENT_MAP Map,
    uint32 Ws,
    uint32 WsPos,
    uint32 *We,
    PEXTENT_MAP Out,
    uint32 *Count)
{
    PUDF_COW_MARK mark = CowFindMark(Marks, WsPos), end = &Marks->Mark[Marks->Count];
    uint32 more = *Count - (*We - Ws);

    if (*Count < *We - Ws)
    {
        more = *We - Ws - *Count;
        if (more > UDF_COW_SPARE_ONCE)
            return;
        *Count = CowCutExtents(Vcb, Out, *Count, more);
        Marks->Spare += more;
    }
    else if (more)
    {
        while (mark < end && mark->Index < *We)
            mark++;
        if (CowTakeSpare(Vcb, Map, *We, mark < end ? mark->Index : Marks->Entries, more))
        {
            *We += more;
            Marks->Spare -= min(Marks->Spare, more);
        }
        else
        {
            Marks->Misses++;
        }
    }
}

/* Entries [Ws, We) of the mapping, the first at block WsPos, became Count
 * entries for the same blocks. FALSE when it is time to set the marks anew:
 * the mapping has twice as many entries as at its shortest since they were
 * set and they can be far apart, writes run out of spare entries, or most
 * entries are spare. */
static BOOLEAN
CowMoveMarks(PUDF_COW_MARKS Marks, uint32 Ws, uint32 WsPos, uint32 We, uint32 Count)
{
    PUDF_COW_MARK mark = CowFindMark(Marks, WsPos), end = &Marks->Mark[Marks->Count];

    for (; mark < end && mark->Index < We; mark++)
    {
        if (mark->Index > Ws)
        {
            mark->Index = Ws;
            mark->Block = WsPos;
        }
    }
    if (Count != We - Ws)
    {
        for (; mark < end; mark++)
            mark->Index += Count - (We - Ws);
        Marks->Entries += Count - (We - Ws);
        Marks->Limit = min(Marks->Limit, 2 * Marks->Entries);
    }
    return Marks->Entries <= Marks->Limit && Marks->Misses < UDF_COW_MISSES && Marks->Spare <= Marks->Entries / 2;
}

/* What UDFGetFileAllocationSize returns, with the paging resource held. */
int64
UDFCowAllocationSize(IN PUDF_DATALOC_INFO Dloc)
{
    if (Dloc->DataLoc.Modified == UDF_MAPPING_MARKED)
        return Dloc->CowMarks->Bytes;
    return UDFGetExtentLength(Dloc->DataLoc.Mapping);
}

static VOID
CowFindRange(PUDF_DATALOC_INFO Dloc, LONGLONG Offset, ULONG Length, uint32 BSh, PUDF_COW_RANGE Range)
{
    PEXTENT_MAP map = Dloc->DataLoc.Mapping;
    uint32 pos = 0, i = 0;

    RtlZeroMemory(Range, sizeof(UDF_COW_RANGE));
    Range->First = (uint32)(Offset >> BSh);
    Range->End = Range->First + ((Length + (1 << BSh) - 1) >> BSh);
    if (Dloc->DataLoc.Modified == UDF_MAPPING_MARKED)
    {
        PUDF_COW_MARK mark = CowFindMark(Dloc->CowMarks, Range->First);

        i = mark->Index;
        pos = mark->Block;
    }
    for (; (map[i].extLength & UDF_EXTENT_LENGTH_MASK) && pos < Range->End; i++)
    {
        uint32 s = pos;

        pos += CowEntryBlocks(&map[i], BSh);
        if (pos <= Range->First)
            continue;
        if (!Range->Hi)
        {
            Range->Lo = i;
            Range->LoPos = s;
        }
        Range->Hi = i + 1;
        if ((map[i].extLength >> 30) != EXTENT_RECORDED_ALLOCATED)
            continue;
        Range->Recorded += min(pos, Range->End) - max(s, Range->First);
        Range->Parts++;
    }
}

/* Data kept inside the metadata area (old layouts) is left where it is. */
static BOOLEAN
CowRangeInMetadata(PUDF_COW Cow, PEXTENT_MAP Map, PUDF_COW_RANGE Range, uint32 BSh)
{
    uint32 i, blocks;

    for (i = Range->Lo; i < Range->Hi; i++)
    {
        if ((Map[i].extLength >> 30) != EXTENT_RECORDED_ALLOCATED)
            continue;
        blocks = ((Map[i].extLength & UDF_EXTENT_LENGTH_MASK) + (1 << BSh) - 1) >> BSh;
        if (!Map[i].extLocation || CowInRuns(Cow, Map[i].extLocation) ||
            CowInRuns(Cow, Map[i].extLocation + blocks - 1))
            return TRUE;
    }
    return FALSE;
}

/*
 * Switch the recorded blocks of Range to New, which holds exactly that many,
 * and free New. Returns the replaced blocks, or NULL when there was no
 * memory; the mapping and New are then as they were.
 *
 * Only the entries for the range change: they are edited in the mapping's
 * own buffer, and spare entries make up for the difference in a long one.
 * The rest moves when there are none, to a larger buffer when the entries
 * outgrow the room CowMapRoom knows it has. A map whose entry count goes back
 * and forth across an eighth step can move while its buffer still had room.
 */
static PUDF_COW_FREE
CowSwitchRange(PVCB Vcb, PUDF_DATALOC_INFO Dloc, PUDF_COW_RANGE Range, PEXTENT_MAP New)
{
    PEXTENT_MAP map = Dloc->DataLoc.Mapping, newMap = NULL, out;
    EXTENT_MAP local[32];
    PUDF_COW_FREE node;
    uint32 lo = Range->Lo, hi = Range->Hi, BSh = Vcb->SectorShift;
    uint32 n = 0, m, ws, wsPos, we, r = 0, freed = 0, newCount = 0, room;
    BOOLEAN grow = FALSE, marked = Dloc->DataLoc.Modified == UDF_MAPPING_MARKED;

    for (m = 0; New[m].extLength & UDF_EXTENT_LENGTH_MASK; m++)
        ;

    /* The entries for the range, with one neighbour on each side so the
     * new blocks can join them. */
    ws = lo ? lo - 1 : lo;
    wsPos = ws < lo ? Range->LoPos - CowEntryBlocks(&map[ws], BSh) : Range->LoPos;
    we = (map[hi].extLength & UDF_EXTENT_LENGTH_MASK) ? hi + 1 : hi;
    room = 3 * (hi - lo) + m + 2;
    out = room <= RTL_NUMBER_OF(local) ? local : (PEXTENT_MAP)MyAllocatePool__(NonPagedPool, room * sizeof(EXTENT_MAP));
    node = (PUDF_COW_FREE)MyAllocatePool__(NonPagedPool, sizeof(UDF_COW_FREE) + Range->Parts * sizeof(EXTENT_MAP));
    if (out && node)
    {
        if (ws < lo)
            CowAppend(Vcb, out, &r, &map[ws]);
        CowRelocateRange(Vcb, map, lo, hi, Range->LoPos, Range->First, Range->End, New, out, &r, node->Map, &freed);
        if (we > hi)
            CowAppend(Vcb, out, &r, &map[hi]);
        ASSERT(r <= room && freed <= Range->Parts);
        if (marked)
            CowFitRange(Vcb, Dloc->CowMarks, map, ws, wsPos, &we, out, &r);
        if (r != we - ws)
        {
            /* The entries after the range move; find where they end. */
            if (marked)
                n = Dloc->CowMarks->Entries;
            else
                for (n = we; map[n].extLength & UDF_EXTENT_LENGTH_MASK; n++)
                    ;
            newCount = n - (we - ws) + r;
            grow = newCount + 1 > CowMapRoom(n + 1);
            if (grow)
                newMap = (PEXTENT_MAP)MyAllocatePool__(NonPagedPool, (newCount + 1) * sizeof(EXTENT_MAP));
        }
    }
    if (!out || !node || (grow && !newMap))
    {
        if (out && out != local)
            MyFreePool__(out);
        if (node)
            MyFreePool__(node);
        return NULL;
    }
    node->Map[freed].extLocation = 0;
    node->Map[freed].extLength = 0;
    node->Next = NULL;
    MyFreePool__(New);

    /* Switch the range to the new blocks; the terminator moves with the
     * entries after the range. The new generation makes the next file
     * entry flush rebuild its allocation descriptors. */
    if (grow)
    {
        RtlCopyMemory(newMap, map, ws * sizeof(EXTENT_MAP));
        RtlCopyMemory(&newMap[ws], out, r * sizeof(EXTENT_MAP));
        RtlCopyMemory(&newMap[ws + r], &map[we], (n - we + 1) * sizeof(EXTENT_MAP));
        Dloc->DataLoc.Mapping = newMap;
        MyFreePool__(map);
    }
    else
    {
        if (r != we - ws)
            RtlMoveMemory(&map[ws + r], &map[we], (n - we + 1) * sizeof(EXTENT_MAP));
        RtlCopyMemory(&map[ws], out, r * sizeof(EXTENT_MAP));
    }
    if (out != local)
        MyFreePool__(out);
    node->Gen = InterlockedIncrement((PLONG)&Dloc->CowDataGen);
    if (marked)
        marked = CowMoveMarks(Dloc->CowMarks, ws, wsPos, we, r);
    if (!marked)
        marked = CowSetMarks(Vcb, Dloc);
    Dloc->DataLoc.Modified = marked ? UDF_MAPPING_MARKED : TRUE;
    Dloc->AllocLoc.Modified = TRUE;
    if (Vcb->Cow)
        Vcb->Cow->DataBlocksMoved += Range->Recorded;
    return node;
}

/*
 * How a non-cached write of [Offset, Offset + Length) goes to the disk.
 * Called with the paging resource held, shared or exclusive.
 */
UDF_WRITE_PATH
UDFCowPlanWrite(IN PVCB Vcb, IN PFCB Fcb, IN LONGLONG Offset, IN ULONG Length)
{
    UDF_WRITE_PATH path = UdfWriteInPlace;
    PUDF_DATALOC_INFO dloc;
    UDF_COW_RANGE range;

    if (!Length || (Offset & (Vcb->SectorSize - 1)) || !Fcb->FileInfo || !(dloc = Fcb->FileInfo->Dloc) ||
        !dloc->DataLoc.Mapping || dloc->DataLoc.Offset ||
        FlagOn(Fcb->FcbState, UDF_FCB_DIRECTORY | UDF_FCB_EMBEDDED_DATA | UDF_FCB_PAGING_FILE))
        return UdfWriteExclusive;
    CowFindRange(dloc, Offset, Length, Vcb->SectorShift, &range);
    if (range.Recorded != range.End - range.First)
        return UdfWriteExclusive;
    /* While copy-on-write is off for the metadata area to grow, this waits
     * until it is on again. */
    UDFAcquireResourceShared(&(Vcb->MetadataGrowResource), TRUE);
    if (CowDataEligible(Vcb, Fcb) && !CowRangeInMetadata(Vcb->Cow, dloc->DataLoc.Mapping, &range, Vcb->SectorShift))
        path = UdfWriteNewBlocks;
    UDFReleaseResource(&(Vcb->MetadataGrowResource));
    return path;
}

/* Give back blocks no mapping was switched to. They can be used again at once. */
VOID
UDFCowDiscardData(IN PVCB Vcb, IN PEXTENT_MAP Blocks)
{
    UDFMarkSpaceAsXXX(Vcb, 0, Blocks, AS_FREE);
    MyFreePool__(Blocks);
}

/* Blocks in the frees from List on, counted up to Enough. */
static uint32
CowCountFrees(PVCB Vcb, PUDF_COW_FREE List, uint32 Enough)
{
    uint32 count = 0, i;

    for (; List && count < Enough; List = List->Next)
        for (i = 0; List->Map[i].extLength & UDF_EXTENT_LENGTH_MASK; i++)
            count += CowEntryBlocks(&List->Map[i], Vcb->SectorShift);
    return count;
}

/* Whether UDFCowMakeRoom can help: enough blocks wait only for the file's
 * entry or a checkpoint, or frees are just being applied, by a checkpoint or
 * because copy-on-write went off for the metadata area to grow. Called with
 * BitMapResource1 held. */
static BOOLEAN
CowRoomWaiting(PVCB Vcb, PUDF_DATALOC_INFO Dloc)
{
    PUDF_COW cow = Vcb->Cow;
    uint32 count;
    KIRQL irql;

    if (!cow || cow->Freeing)
        return TRUE;
    count = CowCountFrees(Vcb, cow->Replaced, UDF_COW_ROOM_BLOCKS);
    KeAcquireSpinLock(&Vcb->CowDataLock, &irql);
    count += CowCountFrees(Vcb, Dloc->CowDataFrees, UDF_COW_ROOM_BLOCKS);
    KeReleaseSpinLock(&Vcb->CowDataLock, irql);
    return count >= UDF_COW_ROOM_BLOCKS;
}

/* Blocks for a write to put file data in, marked recorded so the write can
 * use them as they are. No mapping refers to them yet: hand them to
 * UDFCowSwitchData or UDFCowDiscardData. NULL if there is no room; Waiting
 * then tells if UDFCowMakeRoom can make some. */
PEXTENT_MAP
UDFCowAllocData(IN PIRP_CONTEXT IrpContext, IN PVCB Vcb, IN PFCB Fcb, IN uint32 Blocks, OUT PBOOLEAN Waiting)
{
    EXTENT_INFO alloc = {0};
    uint32 ref = Vcb->MetadataPhysRef, i;
    NTSTATUS status;

    /* Held throughout, so nothing is freed after the search and before the
     * look at what waits. */
    UDFAcquireResourceExclusive(&(Vcb->BitMapResource1), TRUE);
    status = UDFAllocFreeExtent(
        IrpContext, Vcb, ((int64)Blocks) << Vcb->SectorShift, UDFPartStart(Vcb, ref), UDFPartEnd(Vcb, ref), &alloc,
        Fcb->FileInfo->Dloc->DataLoc.Flags);
    *Waiting = !NT_SUCCESS(status) && CowRoomWaiting(Vcb, Fcb->FileInfo->Dloc);
    UDFReleaseResource(&(Vcb->BitMapResource1));
    if (!NT_SUCCESS(status) || !alloc.Mapping)
    {
        if (alloc.Mapping)
            UDFCowDiscardData(Vcb, alloc.Mapping);
        return NULL;
    }
    for (i = 0; alloc.Mapping[i].extLength & UDF_EXTENT_LENGTH_MASK; i++)
        alloc.Mapping[i].extLength &= UDF_EXTENT_LENGTH_MASK;
    return alloc.Mapping;
}

/*
 * Write the entry of a file from its mapping, which the paging resource,
 * held exclusive, keeps as it is. That releases the blocks writes replaced.
 * The main resource comes before the paging resource, so this doesn't wait
 * for it: if another thread has it, a later write writes the entry.
 */
NTSTATUS
UDFCowWriteEntry(IN PIRP_CONTEXT IrpContext, IN PVCB Vcb, IN PFCB Fcb)
{
    PERESOURCE main = &Fcb->FcbNonpaged->FcbResource;
    BOOLEAN owned, taken;
    NTSTATUS status = STATUS_LOCK_NOT_GRANTED;

    KeEnterCriticalRegion();
    owned = ExIsResourceAcquiredSharedLite(main);
    taken = !owned && ExAcquireResourceExclusiveLite(main, FALSE);
    if (owned || taken)
    {
        status = UDFFlushFE(
            IrpContext, Vcb, Fcb->FileInfo,
            UDFGetRefPartNumByPhysLba(Vcb, Fcb->FileInfo->Dloc->FELoc.Mapping[0].extLocation));
        if (taken)
            ExReleaseResourceLite(main);
    }
    KeLeaveCriticalRegion();
    return status;
}

/*
 * UDFCowAllocData found no room, but blocks that writes replaced are waiting
 * to be freed. Rather than have the write go over data the last checkpoint
 * points to, write the file's entry, commit it, and use the blocks that
 * frees. Called with the paging resource held exclusive. The volume resource
 * comes before that, so a paging write, which doesn't hold it, only tries.
 */
PEXTENT_MAP
UDFCowMakeRoom(IN PIRP_CONTEXT IrpContext, IN PVCB Vcb, IN PFCB Fcb, IN uint32 Blocks)
{
    PUDF_DATALOC_INFO dloc = Fcb->FileInfo->Dloc;
    PEXTENT_MAP blocks;
    LARGE_INTEGER delay;
    BOOLEAN held, waiting;
    int tries;

    delay.QuadPart = -10LL * 1000;
    held = !ExIsResourceAcquiredSharedLite(&Vcb->VcbResource) && CowQuiesce(Vcb, NULL, FALSE);
    /* One write at a time does this. The others find what it freed. */
    UDFAcquireResourceExclusive(&(Vcb->MetadataGrowResource), TRUE);
    for (tries = 0;; tries++)
    {
        blocks = UDFCowAllocData(IrpContext, Vcb, Fcb, Blocks, &waiting);
        if (blocks || !waiting || tries == UDF_COW_ROOM_TRIES)
            break;
        if (dloc->CowDataFrees && !NT_SUCCESS(UDFCowWriteEntry(IrpContext, Vcb, Fcb)))
            break;
        if (!NT_SUCCESS(CowCheckpoint(IrpContext, Vcb, TRUE)))
            break;
        /* A flush or the checkpoint thread can have got to them first. */
        while (Vcb->Cow && Vcb->Cow->Freeing)
            KeDelayExecutionThread(KernelMode, FALSE, &delay);
    }
    UDFReleaseResource(&(Vcb->MetadataGrowResource));
    if (held)
        ExReleaseResourceLite(&Vcb->VcbResource);
    return blocks;
}

/*
 * Called with the paging resource held exclusive, once the data of a write
 * of [Offset, Offset + Length) is in Blocks. Points that part of the file to
 * them and returns the blocks it replaced, for UDFCowRelocateDone. NULL when
 * the mapping stays as it was, because there was no memory or the range is
 * no longer all recorded; Blocks then still belong to the caller.
 */
PUDF_COW_FREE
UDFCowSwitchData(IN PVCB Vcb, IN PFCB Fcb, IN LONGLONG Offset, IN ULONG Length, IN PEXTENT_MAP Blocks)
{
    PUDF_DATALOC_INFO dloc = Fcb->FileInfo->Dloc;
    UDF_COW_RANGE range;
    PUDF_COW_FREE old;

    if (!dloc->DataLoc.Mapping || dloc->DataLoc.Offset)
        return NULL;
    CowFindRange(dloc, Offset, Length, Vcb->SectorShift, &range);
    if (range.Recorded != range.End - range.First)
        return NULL;
    UDFAcquireResourceShared(&(Vcb->MetadataGrowResource), TRUE);
    old = CowSwitchRange(Vcb, dloc, &range, Blocks);
    UDFReleaseResource(&(Vcb->MetadataGrowResource));
    return old;
}

/*
 * Called with the paging resource held exclusive, before a non-cached
 * write of [Offset, Offset + Length) that isn't all recorded yet. Moves the
 * recorded part of that range to new blocks so the write does not overwrite
 * data the last checkpoint still points to. Returns the replaced blocks, to
 * be handed to UDFCowRelocateDone after the write, or NULL when nothing moved
 * (the write then goes in place).
 */
PUDF_COW_FREE
UDFCowRelocateData(IN PIRP_CONTEXT IrpContext, IN PVCB Vcb, IN PFCB Fcb, IN LONGLONG Offset, IN ULONG Length)
{
    PUDF_DATALOC_INFO dloc = Fcb->FileInfo->Dloc;
    UDF_COW_RANGE range;
    PEXTENT_MAP blocks;
    PUDF_COW_FREE old;
    BOOLEAN move = FALSE, waiting;

    if (!Length || (Offset & (Vcb->SectorSize - 1)))
        return NULL;
    UDFAcquireResourceShared(&(Vcb->MetadataGrowResource), TRUE);
    if (CowDataEligible(Vcb, Fcb))
    {
        CowFindRange(dloc, Offset, Length, Vcb->SectorShift, &range);
        move = range.Recorded && !CowRangeInMetadata(Vcb->Cow, dloc->DataLoc.Mapping, &range, Vcb->SectorShift);
    }
    UDFReleaseResource(&(Vcb->MetadataGrowResource));
    if (!move)
        return NULL;
    blocks = UDFCowAllocData(IrpContext, Vcb, Fcb, range.Recorded, &waiting);
    if (!blocks && waiting)
    {
        blocks = UDFCowMakeRoom(IrpContext, Vcb, Fcb, range.Recorded);
        /* Writing the file entry can have joined extents. */
        CowFindRange(dloc, Offset, Length, Vcb->SectorShift, &range);
    }
    if (!blocks)
        return NULL; // no room for a copy: write in place
    UDFAcquireResourceShared(&(Vcb->MetadataGrowResource), TRUE);
    old = CowSwitchRange(Vcb, dloc, &range, blocks);
    UDFReleaseResource(&(Vcb->MetadataGrowResource));
    if (!old)
        UDFCowDiscardData(Vcb, blocks);
    return old;
}

/* Queue the blocks a relocation replaced on the file until its entry is
 * written with the new mapping. */
VOID
UDFCowRelocateDone(IN PVCB Vcb, IN PUDF_DATALOC_INFO Dloc, IN PUDF_COW_FREE Old)
{
    KIRQL irql;

    if (!Old)
        return;
    KeAcquireSpinLock(&Vcb->CowDataLock, &irql);
    Old->Next = Dloc->CowDataFrees;
    Dloc->CowDataFrees = Old;
    KeReleaseSpinLock(&Vcb->CowDataLock, irql);
}

/* Release the blocks the file entry just written no longer refers to, which
 * the next checkpoint frees, or all. */
static VOID
CowReleaseDataFrees(PVCB Vcb, PUDF_DATALOC_INFO Dloc, BOOLEAN All)
{
    PUDF_COW_FREE ready = NULL, last = NULL, keep = NULL, node, next;
    PUDF_COW cow;
    KIRQL irql;

    if (!Dloc->CowDataFrees)
        return;
    KeAcquireSpinLock(&Vcb->CowDataLock, &irql);
    for (node = Dloc->CowDataFrees; node; node = next)
    {
        next = node->Next;
        if (All || node->Gen - Dloc->CowDataGenBuilt <= 0)
        {
            if (!ready)
                last = node;
            node->Next = ready;
            ready = node;
        }
        else
        {
            node->Next = keep;
            keep = node;
        }
    }
    Dloc->CowDataFrees = keep;
    KeReleaseSpinLock(&Vcb->CowDataLock, irql);
    if (ready && !All)
    {
        UDFAcquireResourceExclusive(&(Vcb->BitMapResource1), TRUE);
        cow = Vcb->Cow;
        if (cow)
        {
            last->Next = cow->Replaced;
            cow->Replaced = ready;
            ready = NULL;
        }
        UDFReleaseResource(&(Vcb->BitMapResource1));
    }
    /* With copy-on-write on these wait two checkpoints in cow.c. */
    for (node = ready; node; node = next)
    {
        next = node->Next;
        UDFMarkSpaceAsXXX(Vcb, 0, node->Map, AS_DISCARDED);
        MyFreePool__(node);
    }
}

/* The file entry was written; release what its mapping no longer uses. */
VOID
UDFCowDataFeWritten(IN PVCB Vcb, IN PUDF_DATALOC_INFO Dloc)
{
    CowReleaseDataFrees(Vcb, Dloc, FALSE);
}

/* The in-memory file is going away. A modified entry has been written by
 * now (or the file was deleted), so nothing points to these blocks. */
VOID
UDFCowDataDlocGone(IN PVCB Vcb, IN PUDF_DATALOC_INFO Dloc)
{
    CowReleaseDataFrees(Vcb, Dloc, TRUE);
}
