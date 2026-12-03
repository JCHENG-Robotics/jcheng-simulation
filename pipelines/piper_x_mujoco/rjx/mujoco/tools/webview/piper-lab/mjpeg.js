const boundary = '--frame'
const headerEnd = [13, 10, 13, 10]
const maxFrame = 1024 * 1024
const decoder = new TextDecoder()

export async function* jpegFrames(stream) {
  const reader = stream.getReader()
  let buffer = new Uint8Array()
  let length = null
  let ended = false
  try {
    while (true) {
      const { value, done } = await reader.read()
      if (done) {
        ended = true
        return
      }
      const combined = new Uint8Array(buffer.length + value.length)
      combined.set(buffer)
      combined.set(value, buffer.length)
      buffer = combined
      while (buffer.length) {
        if (length === null) {
          const offset = buffer.findIndex((byte, i) =>
            byte === 13 && headerEnd.every((b, j) => buffer[i + j] === b))
          if (offset === -1) {
            if (buffer.length > 4096) throw Error('MJPEG 帧头不完整')
            break
          }
          const header = decoder.decode(buffer.subarray(0, offset))
          const match = header.match(/^Content-Length:\s*(\d+)\s*$/mi)
          length = Number(match?.[1])
          if (!header.trimStart().startsWith(boundary) || !Number.isInteger(length) || length < 1 || length > maxFrame) {
            throw Error('MJPEG 帧头无效')
          }
          buffer = buffer.subarray(offset + headerEnd.length)
        }
        if (buffer.length < length) break
        const jpeg = buffer.subarray(0, length)
        buffer = buffer.subarray(length)
        length = null
        yield jpeg
      }
    }
  } finally {
    try {
      if (!ended) await reader.cancel()
    } finally {
      reader.releaseLock()
    }
  }
}
