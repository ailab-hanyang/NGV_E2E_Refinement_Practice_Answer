"""1D Neighborhood Attention. 각 위치가 주변 kernel_size 개 위치에만 어텐션하고 상대 위치 편향(rpb)을 더한다."""
from functools import lru_cache

import torch
import torch.nn as nn
import torch.nn.functional as F


@lru_cache(maxsize=None)
def _neighborhood(length: int, kernel_size: int, dilation: int):
    """질의 i 마다 이웃 키의 위치와 rpb 열 번호. 둘 다 (length, kernel_size)."""
    ns = kernel_size // 2

    def window_start(i):
        if dilation <= 1:
            return max(i - ns, 0) + (i + ns >= length) * (length - i - ns - 1)
        if i - ns * dilation < 0:
            return i % dilation
        if i + ns * dilation >= length:
            imodd = i % dilation
            a = (length // dilation) * dilation
            b = length - a
            if imodd < b:
                return length - b + imodd - 2 * ns * dilation
            return a + imodd - kernel_size * dilation
        return i - ns * dilation

    def pb_start(i):
        if dilation <= 1:
            return ns + (i < ns) * (ns - i) + (i + ns >= length) * (length - i - 1 - ns)
        if i - ns * dilation < 0:
            return kernel_size - 1 - (i // dilation)
        if i + ns * dilation >= length:
            return (length - i - 1) // dilation
        return ns

    keys = torch.tensor([[window_start(i) + j * dilation for j in range(kernel_size)] for i in range(length)])
    bias = torch.tensor([[pb_start(i) + j for j in range(kernel_size)] for i in range(length)])
    return keys, bias


class NeighborhoodAttention1D(nn.Module):
    def __init__(
        self,
        dim,
        num_heads,
        kernel_size,
        dilation=1,
        bias=True,
        qkv_bias=True,
        qk_scale=None,
        attn_drop=0.0,
        proj_drop=0.0,
    ):
        super().__init__()
        assert kernel_size > 1 and kernel_size % 2 == 1, f"kernel_size 는 1 보다 큰 홀수여야 한다: {kernel_size}"
        assert dilation is None or dilation >= 1, f"dilation 은 1 이상이어야 한다: {dilation}"
        self.num_heads = num_heads
        self.head_dim = dim // num_heads
        self.scale = qk_scale or self.head_dim**-0.5
        self.kernel_size = kernel_size
        self.dilation = dilation or 1
        self.window_size = self.kernel_size * self.dilation

        self.qkv = nn.Linear(dim, dim * 3, bias=qkv_bias)
        if bias:
            self.rpb = nn.Parameter(torch.zeros(num_heads, 2 * kernel_size - 1))
            nn.init.trunc_normal_(self.rpb, std=0.02, mean=0.0, a=-2.0, b=2.0)
        else:
            self.register_parameter("rpb", None)
        self.attn_drop = nn.Dropout(attn_drop)
        self.proj = nn.Linear(dim, dim)
        self.proj_drop = nn.Dropout(proj_drop)

    def forward(self, x):
        B, Lp, C = x.shape
        pad_r = max(0, self.window_size - Lp)
        if pad_r:  # 창보다 짧으면 뒤를 0 으로 채운다(채운 자리도 키로 쓰인다)
            x = F.pad(x, (0, 0, 0, pad_r))
        L = x.shape[1]
        q, k, v = self.qkv(x).reshape(B, L, 3, self.num_heads, self.head_dim).permute(2, 0, 3, 1, 4)
        q = q * self.scale
        keys, bias = (t.to(x.device) for t in _neighborhood(L, self.kernel_size, self.dilation))
        attn = torch.einsum("bhld,bhlkd->bhlk", q, k[:, :, keys])
        if self.rpb is not None:
            attn = attn + self.rpb[:, bias]
        attn = self.attn_drop(attn.softmax(dim=-1))
        x = torch.einsum("bhlk,bhlkd->bhld", attn, v[:, :, keys])
        x = x.permute(0, 2, 1, 3).reshape(B, L, C)[:, :Lp]
        return self.proj_drop(self.proj(x))

    def extra_repr(self) -> str:
        return (
            f"head_dim={self.head_dim}, num_heads={self.num_heads}, "
            f"kernel_size={self.kernel_size}, dilation={self.dilation}, rel_pos_bias={self.rpb is not None}"
        )
