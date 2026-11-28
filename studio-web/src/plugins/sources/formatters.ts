import type { OpenDatasetSummary } from '../../sdk/types'

export function formatBytes(bytes: number): string {
  if (bytes >= 1024 * 1024) return `${(bytes / (1024 * 1024)).toFixed(2)} MB`
  if (bytes >= 1024) return `${(bytes / 1024).toFixed(1)} KB`
  return `${bytes} B`
}

export function formatPointsOrFrames(ds: OpenDatasetSummary): string {
  const n = ds.points_or_frames
  if (!n || n <= 0) return ''
  const unit = ds.category === 'pointcloud' ? 'pts' : ds.category === 'trajectory' ? 'poses' : 'msgs'
  if (n >= 1000) return `${(n / 1000).toFixed(1)}k ${unit}`
  return `${n} ${unit}`
}

export function formatBadgeClass(ds: OpenDatasetSummary): string {
  if (ds.category === 'pointcloud') return 'rs-badge--blue'
  if (ds.category === 'trajectory') return 'rs-badge--ok'
  return 'rs-badge--warn'
}

export function formatDisplayBadge(ds: OpenDatasetSummary): string {
  const lowerName = ds.name.toLowerCase()
  const lowerFmt = ds.format.toLowerCase()
  if (
    lowerName.includes('ros2_humble_zstd_cdr') ||
    (lowerFmt.includes('mcap') && (lowerFmt.includes('zstd') || lowerFmt.includes('cdr')))
  ) {
    return ds.format.includes('zstd+CDR') ? ds.format : 'mcap_v0 (zstd+CDR)'
  }
  return ds.format
}
